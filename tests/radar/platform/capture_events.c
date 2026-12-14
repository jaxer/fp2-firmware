#include "mailbox_port.h"
// Fake NOR/UART/mailbox edges; production append counters and trigger flow.
#include "mss_capture.h"
#include "mss_flash.h"
#include "radar_capture_store.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t flash[0x800000];
static Fp2RadarCaptureAck sent;
static unsigned reports[48];
bool fp2_mss_flash_map_read(void) {return true;}
void fp2_mss_flash_read_mapped(uint32_t address,void *output,size_t size) {
    assert(address+size<=sizeof(flash));memcpy(output,flash+address,size);
}
bool fp2_mss_flash_program_erased_page(uint32_t address,const uint8_t *bytes,size_t size,bool *readable) {
    assert(!(address&7));assert(size && size<=256 && (address&255)+size<=256);
    assert(address+size<=sizeof(flash));
#ifdef FP2_CAPTURE_TEST_PAGE
    FP2_CAPTURE_TEST_PAGE(address,bytes,size);
#endif
    for (size_t i=0;i<size;++i) {assert(flash[address+i]==255);flash[address+i]&=bytes[i];}
    *readable=true;return true;
}
bool fp2_mss_flash_program_erased_word(uint32_t address,const uint8_t bytes[8],bool *readable) {
    return fp2_mss_flash_program_erased_page(address,bytes,8,readable);
}
bool fp2_radar_mailbox_send(Fp2RadarMailbox *mailbox,uint8_t channel,const uint8_t *bytes,size_t size) {
    (void)mailbox;assert(channel==6 && size==16);memcpy(&sent,bytes,16);return true;
}
void fp2_radar_host_capture_report(Fp2RadarHostLink *host,uint16_t field,uint32_t value) {
    (void)host;if ((field&255)<sizeof(reports)/sizeof(*reports)) reports[field&255]=value;
}
void fp2_mss_flight_freeze(uint32_t frame,uint32_t events,const uint32_t counters[8]) {(void)frame;(void)events;(void)counters;}
uint32_t fp2_mss_flight_bytes(void) {
#ifdef FP2_CAPTURE_TEST_FLIGHT_BYTES
    return FP2_CAPTURE_TEST_FLIGHT_BYTES;
#else
    return 512;
#endif
}
bool fp2_mss_flight_read(void *c,uint32_t offset,void *bytes,size_t size) {
#ifdef FP2_CAPTURE_TEST_FLIGHT_READ
    return FP2_CAPTURE_TEST_FLIGHT_READ(c,offset,bytes,size);
#else
    (void)c;(void)offset;memset(bytes,0,size);return true;
#endif
}
static uint8_t dss_l2[0x40000],dss_l3[0xc0000];
static const volatile uint8_t *fixture_alias(uint32_t address) {
    if (address>=0x577e0000 && address<0x57820000) return dss_l2+address-0x577e0000;
    assert(address>=0x51000000 && address<0x510c0000);return dss_l3+address-0x51000000;
}
#define FP2_CAPTURE_DSS_ALIAS(address) fixture_alias(address)
// Deliberate white-box reset of the adapter between fake power cycles. All
// externally exercised rules run through its real public calls/NOR adapter.
#include "mss_capture.c"
static void frame(Fp2RadarMailbox *mailbox,Fp2RadarHostLink *host,unsigned number,unsigned events) {
    Fp2RadarCaptureHeader h={.magic=FP2_CAPTURE_MAGIC,.version=1,.header_bytes=512,
        .record_bytes=512,.frame_number=number,
        .ranges=212,.loops=72,.antennas=12,.history_frames=8,.waveform=1,
        .dynamic_count=2}; // Below the former three-dynamic-point trigger.
    const uint32_t timing[4]={FP2_CAPTURE_TIMING_MAGIC,100,46,0};
    memcpy(h.reserved+40,timing,sizeof(timing));
    memcpy(dss_l2,&h,sizeof(h));
    fp2_mss_capture_observe(2,number*100);
    fp2_mss_capture_events(number,events);
    const Fp2RadarCaptureRequest r={FP2_CAPTURE_MAGIC,0x7e0000,number,0x20000000};
    fp2_mss_capture_receive(&r);
    for (unsigned i=0;i<200000;++i) {
        fp2_mss_capture_poll(mailbox,host,1000+number*100+i/100,false);
        if (capture.phase==CAP_IDLE && !capture.writing && !capture.queued.valid) return;
    }
    assert(!"capture operation exceeded bounded polling budget");
}
int main(void) {
    memset(flash,255,sizeof(flash));
    Fp2RadarMailbox mailbox={0};Fp2RadarHostLink host={0};
    const uint32_t header[]={0x52325046,1,0xfffffffe,0x52325046};
    memcpy(flash+0x550000,header,sizeof(header));
    const uint32_t arm[]={0,0xffffffff,0,0,0,0};
    memcpy(flash+0x540000,arm,sizeof(arm));
    fp2_mss_capture_set_generation(1);
    frame(&mailbox,&host,101,FP2_CAPTURE_EVENT_BIRTH);
    assert(sent.frame_number==101 && !sent.reserved && capture.counters[4]==0);
    frame(&mailbox,&host,102,FP2_CAPTURE_EVENT_PRESENCE);
    assert(sent.magic==FP2_CAPTURE_ACK && sent.frame_number==102 && sent.reserved==0);
    Fp2RadarCaptureHeader saved;memcpy(&saved,flash+0x1c9000,sizeof(saved));
    uint32_t causal;memcpy(&causal,saved.reserved,4);
    assert(saved.magic==FP2_CAPTURE_COMPACT_MAGIC && saved.frame_number==102 && causal==102);
    assert(capture.counters[1]==1 && capture.raw_seen==0 && capture.compact_taken==1);
    assert(capture.checkpoint_stage==FP2_CAPTURE_CHECKPOINT_FLASH_COMPLETE);
    assert(capture.checkpoint_ms>=capture.observed_ms);
    frame(&mailbox,&host,103,FP2_CAPTURE_EVENT_BIRTH);
    assert(!sent.reserved && capture.compact_taken==1);
    frame(&mailbox,&host,123,0);
    assert(capture.compact_taken==2 && capture.counters[4]==2);
    memcpy(&saved,flash+0x1e9000,sizeof(saved));
    assert(saved.magic==FP2_CAPTURE_COMPACT_MAGIC && saved.frame_number==123);
    frame(&mailbox,&host,124,FP2_CAPTURE_EVENT_FALL);
    assert(capture.compact_taken==3);
    frame(&mailbox,&host,125,FP2_CAPTURE_EVENT_ZONE);
    assert(capture.counters[3]==1 && capture.counters[4]==3);
    fp2_mss_capture_observe(0,60001);
    assert(capture.histogram_valid && capture.completed_histogram[1]==6);
    for (unsigned i=0;i<64;++i) fp2_mss_capture_poll(&mailbox,&host,15000+i,false);
    memset(&capture,0,sizeof(capture));
    fp2_mss_capture_set_generation(1);
    fp2_mss_capture_poll(&mailbox,&host,1000,false);
    assert(capture.counters[0]==2 && capture.counters[1]==2 && capture.counters[3]==1);
    assert(capture.raw_seen==0 && capture.class_count[0]==1); // Compact presence quota survives reset.
    // A missing decision cannot hold the only cube forever.
    const Fp2RadarCaptureRequest stalled={FP2_CAPTURE_MAGIC,0x7e0000,999,0x20000000};
    fp2_mss_capture_receive(&stalled);
    fp2_mss_capture_poll(&mailbox,&host,2000,false);
    fp2_mss_capture_poll(&mailbox,&host,5001,false);
    assert(capture.phase==CAP_IDLE && sent.frame_number==999 && sent.status==FP2_CAPTURE_FAILED);
    assert(capture.counters[7]==1);
    // Torn counter commit preserves the previous totals and consumes its slot.
    for (unsigned i=0;i<64;++i) fp2_mss_capture_poll(&mailbox,&host,1100+i,false);
    const uint32_t at=capture.counter_address;flash[at+8]=0;
    memset(&capture,0,sizeof(capture));
    fp2_mss_capture_set_generation(1);
    fp2_mss_capture_poll(&mailbox,&host,1000,false);
    assert(capture.counters[0]==3 && capture.counters[1]==2 && capture.counter_address==at+64);
    assert(capture.class_count[1]==1 && capture.class_count[3]==1);
    fp2_mss_capture_set_generation(1);
    frame(&mailbox,&host,1000,FP2_CAPTURE_EVENT_FALL);
    assert(capture.class_count[1]==2);
    frame(&mailbox,&host,1001,FP2_CAPTURE_EVENT_FALL);
    assert(capture.class_count[1]==2); // Same-class chatter cannot fill storage.
    frame(&mailbox,&host,20000,FP2_CAPTURE_EVENT_FALL);
    frame(&mailbox,&host,39000,FP2_CAPTURE_EVENT_FALL);
    assert(capture.class_count[1]==4);
    frame(&mailbox,&host,58000,FP2_CAPTURE_EVENT_FALL);
    assert(capture.class_count[1]==4); // Session-wide quota survives resets.
    fp2_mss_capture_observe(0,7200000);
    fp2_mss_capture_events(72000,0);
    assert(capture.event_bits&FP2_CAPTURE_EVENT_BASELINE);
    frame(&mailbox,&host,72000,FP2_CAPTURE_EVENT_BASELINE);
    assert(capture.class_count[2]==1); // Falls leave space for quiet baselines.
    frame(&mailbox,&host,73000,FP2_CAPTURE_EVENT_UNCONFIRMED);
    assert(capture.class_count[3]==1);
    puts("Deferred birth, immediate next decision, falling edge, bounded storage and per-minute counters: pass");
    return 0;
}
