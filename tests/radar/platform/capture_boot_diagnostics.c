#include "mailbox_port.h"
// Reuse the isolated NOR/UART/mailbox ports, not a second capture implementation.
#define main capture_event_reference_main
#include "capture_events.c"
#undef main

static void poll_steps(Fp2RadarMailbox *mailbox,Fp2RadarHostLink *host,uint32_t now,unsigned n) {
    for (unsigned i=0;i<n;++i) fp2_mss_capture_poll(mailbox,host,now+i,false);
}

static void seed_record(uint32_t address,unsigned version,uint32_t boots,uint32_t births,
                        uint32_t cause,uint32_t stage,uint32_t uptime,uint32_t number) {
    uint32_t row[16]={COUNTER_MAGIC,version,address,boots,births,4,5,6,7,8,9,0,0,0,0,0};
    if (version==2) {
        row[12]=2;
        const uint16_t counts[6]={500,40,30,20,9,1};memcpy(row+13,counts,sizeof(counts));
    } else if (version==3) {
        row[12]=cause;row[13]=stage;row[14]=uptime;row[15]=number;
    }
    row[11]=~fp2_capture_crc32(UINT32_MAX,row,version==1?44:64);
    memcpy(flash+address,row,sizeof(row));
}

static void save_flash(const char *path) {
    FILE *out=fopen(path,"wb");assert(out);
    assert(fwrite(flash,1,sizeof(flash),out)==sizeof(flash));assert(fclose(out)==0);
}

int main(int argc,char **argv) {
    memset(flash,255,sizeof(flash));memset(&capture,0,sizeof(capture));
    Fp2RadarMailbox mailbox={0};Fp2RadarHostLink host={0};
    fp2_mss_capture_boot(0xabcd0001);
    poll_steps(&mailbox,&host,1000,16);
    assert(capture.counters[0]==1 && capture.counter_address==COUNTER_START+128);
    assert(!capture.prior_valid && reports[0x25]==1 && reports[0x20]==0xabcd0001);
    uint32_t words[16];memcpy(words,flash+COUNTER_START+64,sizeof(words));
    assert(words[1]==3 && words[3]==1 && words[12]==0xabcd0001);
    assert(words[13]==FP2_CAPTURE_CHECKPOINT_BOOT && words[14]==0 && words[15]==0);
    const uint32_t crc=words[11];words[11]=0;
    assert(crc==~fp2_capture_crc32(UINT32_MAX,words,sizeof(words)));

    const unsigned points[6]={0,2,6,12,24,64};
    for (unsigned i=0;i<6;++i) fp2_mss_capture_observe(points[i],100+i*100);
    fp2_mss_capture_observe(0,60000);fp2_mss_capture_events(64,0);
    poll_steps(&mailbox,&host,2000,16);
    assert(capture.counter_address==COUNTER_START+256 && reports[0x26]==0);
    for (unsigned i=0;i<6;++i) assert(reports[0x27+i]==1);
    reports[0x27]=0xdead;
    fp2_mss_capture_poll(&mailbox,&host,4000,false);
    assert(reports[0x27]==0xdead); // A completed minute is emitted once, not every second.
    memcpy(words,flash+COUNTER_START+192,sizeof(words));
    assert(words[13]==FP2_CAPTURE_CHECKPOINT_FRAME_COMPLETE && words[14]==60000 && words[15]==64);

    memset(&capture,0,sizeof(capture));fp2_mss_capture_boot(0x44);
    fp2_mss_capture_poll(&mailbox,&host,1000,false);
    assert(capture.counters[0]==2 && capture.prior_valid);
    assert(capture.prior_boot==1 && capture.prior_stage==FP2_CAPTURE_CHECKPOINT_FRAME_COMPLETE);
    assert(capture.prior_ms==60000 && capture.prior_frame==64);
    assert(reports[0x20]==0x44 && reports[0x21]==FP2_CAPTURE_CHECKPOINT_FRAME_COMPLETE);
    assert(reports[0x22]==60000 && reports[0x23]==64 && reports[0x24]==1 && reports[0x25]==3);

    // A v2 occupying the final slot remains valid when no companion fits.
    // Consume every earlier slot as torn, so both real readers reach that tail.
    memset(flash,255,sizeof(flash));memset(&capture,0,sizeof(capture));
    for (uint32_t at=COUNTER_START;at<COUNTER_END-64;at+=64) flash[at]=0;
    fp2_mss_capture_boot(0x55);
    capture.counter_loaded=true;capture.readable=true;capture.counter_address=COUNTER_END-64;
    capture.counters[0]=4;capture.counters[1]=17;capture.counter_dirty=true;
    poll_steps(&mailbox,&host,1000,16);
    assert(capture.counter_full && capture.counter_address==COUNTER_END);
    for (unsigned i=0;i<64;++i) assert(flash[COUNTER_END+i]==255);
    if (argc==3) save_flash(argv[2]);
    memset(&capture,0,sizeof(capture));fp2_mss_capture_boot(0x66);counters_load();
    assert(capture.counters[0]==5 && capture.counters[1]==17 && !capture.prior_valid);

    // v1 totals and v2 histogram coexist with v3 diagnostics. A torn
    // final v3 consumes its slot without replacing the last valid checkpoint.
    memset(flash,255,sizeof(flash));memset(&capture,0,sizeof(capture));
    seed_record(COUNTER_START,1,7,9,0,0,0,0);
    seed_record(COUNTER_START+64,2,7,10,0,0,0,0);
    fp2_mss_capture_boot(0xbeef);counters_load();
    assert(capture.counters[0]==8 && capture.counters[1]==10 && !capture.prior_valid);
    memset(&capture,0,sizeof(capture));
    seed_record(COUNTER_START+128,3,7,10,5,FP2_CAPTURE_CHECKPOINT_FLASH_COMPLETE,123456,1234);
    seed_record(COUNTER_START+192,3,99,999,6,99,99999,999);
    flash[COUNTER_START+192+63]^=1;
    fp2_mss_capture_boot(0xf00d);
    fp2_mss_capture_poll(&mailbox,&host,1000,false);
    assert(capture.counters[0]==8 && capture.counters[1]==10);
    assert(capture.prior_boot==7 && capture.prior_stage==FP2_CAPTURE_CHECKPOINT_FLASH_COMPLETE);
    assert(capture.prior_ms==123456 && capture.prior_frame==1234);
    assert(capture.counter_address==COUNTER_START+256);
    poll_steps(&mailbox,&host,1001,15);
    assert(capture.counter_address==COUNTER_START+384 && !capture.counter_word);
    if (argc>=2) save_flash(argv[1]);
    puts("Capture boot diagnostics: paired v2/v3, prior boot, torn CRC, histogram and UART pass");
    return 0;
}
