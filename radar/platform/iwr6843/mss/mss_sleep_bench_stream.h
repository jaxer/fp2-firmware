#ifndef FP2_MSS_SLEEP_BENCH_STREAM_H
#define FP2_MSS_SLEEP_BENCH_STREAM_H

// Timing-only transport over the installed ESP32's bounded octet logger.
// A packet identifies its bank, capture epoch and word offset.
// Immutable MSS copies survive DSS updates; repeated rotated scans recover log
// loss without splicing words from different RF frames. No product dependency.
enum { FP2_SLEEP_STREAM_HOLD_MS = 180000, FP2_SLEEP_STREAM_WORDS = FP2_SLEEP_DETAIL_WORDS + 1 };
#ifdef FP2_SLEEP_BENCH_SCALAR_STREAM
#define FP2_SLEEP_PATH_TRANSPORT_WORDS FP2_SLEEP_STREAM_PATH_V1_WORDS
#else
#define FP2_SLEEP_PATH_TRANSPORT_WORDS FP2_SLEEP_STREAM_PATH_WORDS
#endif
typedef struct {
    uint32_t words[FP2_SLEEP_STREAM_WORDS];
    uint32_t frame, captured_ms, copy_frame, copy_hash;
    unsigned copy_offset;
    unsigned cursor, rotation, epoch;
    bool valid;
} Fp2SleepBenchStream;
static Fp2SleepBenchStream fp2_sleep_stream[2];
static uint32_t fp2_sleep_stream_path[FP2_SLEEP_PATH_TRANSPORT_WORDS+1];
static unsigned fp2_sleep_path_cursor, fp2_sleep_path_epoch, fp2_sleep_path_rotation;
static bool fp2_sleep_path_valid;

static uint32_t fp2_sleep_stream_hash(const uint32_t *words, unsigned count) {
    uint32_t hash = UINT32_C(2166136261);
    for (unsigned i=0;i<count;++i) hash=(hash^words[i])*UINT32_C(16777619);
    return hash;
}

static void fp2_sleep_stream_capture_path(const uint32_t *words,
    const volatile uint32_t *cc,const volatile uint32_t *history) {
    for (unsigned i=0;i<44;++i) fp2_sleep_stream_path[i]=words[i];
#ifdef FP2_SLEEP_BENCH_SCALAR_STREAM
    fp2_sleep_stream_path[0]=UINT32_C(0x53504433);
#else
    fp2_sleep_stream_path[0]=UINT32_C(0x53504434);
#endif
#ifndef FP2_SLEEP_BENCH_SCALAR_STREAM
    for (unsigned i=0;i<FP2_SLEEP_STREAM_PATH_EXTRA_WORDS;++i)
        fp2_sleep_stream_path[FP2_SLEEP_STREAM_PATH_V1_WORDS+i]=fp2_mss_sleep_acquisition_words[i];
#else
    (void)fp2_mss_sleep_acquisition_words;
#endif
    for (unsigned i=0;i<8;++i) {
        fp2_sleep_stream_path[44+i]=cc[0x4000/4+33*8+i];
        fp2_sleep_stream_path[52+i]=cc[0x4000/4+34*8+i];
    }
    static const unsigned offsets[]={0x2004,0x2024,0x203c,0x304,0x318,0x4};
    for (unsigned i=0;i<6;++i) fp2_sleep_stream_path[60+i]=cc[offsets[i]/4];
    // IWR6843 TPCC has fixed channel-to-PaRAM mapping (CCCFG.CHMAPEXIST=0).
    // The generic EDMA DCHMAP33/34 offsets are reserved on this device. A
    // diagnostic must not probe them: retain the wire slots as unavailable.
    fp2_sleep_stream_path[66]=UINT32_MAX;
    fp2_sleep_stream_path[67]=UINT32_MAX;
    fp2_sleep_stream_path[68]=history[0];
    fp2_sleep_stream_path[69]=history[(19*2304+16)/4];
    fp2_sleep_stream_path[70]=history[(19*2304+23*96+16)/4];
    fp2_sleep_stream_path[71]=cc[0x4000/4+82*8+3];
    fp2_sleep_stream_path[72]=fp2_mss_sleep_fine_history_copies;
    fp2_sleep_stream_path[73]=0; // reserved
    fp2_sleep_stream_path[FP2_SLEEP_PATH_TRANSPORT_WORDS]=
        fp2_sleep_stream_hash(fp2_sleep_stream_path,FP2_SLEEP_PATH_TRANSPORT_WORDS);
    fp2_sleep_path_epoch=(fp2_sleep_path_epoch+1)&31u;
    fp2_sleep_path_cursor=fp2_sleep_path_rotation=0;fp2_sleep_path_valid=true;
}

static bool fp2_sleep_stream_capture(unsigned bank, uint32_t now_ms) {
    Fp2SleepBenchStream *s=fp2_sleep_stream+bank;
    if (s->valid && (now_ms-s->captured_ms<FP2_SLEEP_STREAM_HOLD_MS || s->cursor)) return true;
    const volatile uint32_t *core=(const volatile uint32_t *)(uintptr_t)
        (UINT32_C(0x57000000)+FP2_RADAR_BENCH_DSS);
    const uint32_t sequence=core[FP2_BENCH_SEQUENCE];
    if ((sequence&1) || core[FP2_BENCH_MAGIC]!=FP2_RADAR_BENCH_SLEEP_MAGIC) return s->valid;
    const volatile uint32_t *p=core+FP2_SLEEP_DETAIL_BASE+bank*FP2_SLEEP_DETAIL_WORDS;
    const uint32_t frame=p[FP2_SLEEP_DETAIL_FRAME];
    if (!frame || p[FP2_SLEEP_DETAIL_VERSION]!=UINT32_C(0x53445031) ||
        p[FP2_SLEEP_DETAIL_CLASS]!=bank+FP2_MODE_CLOUD || p[FP2_SLEEP_DETAIL_RANGE]>=128) return s->valid;
    if (s->valid && frame==s->frame) return true;
    s->valid=false;
    if (!s->copy_offset || s->copy_frame!=frame) {
        s->copy_offset=0;s->copy_frame=frame;s->copy_hash=UINT32_C(2166136261);
    }
    // Bound each visit so diagnostic copies cannot occupy the main task for
    // a whole 4.8-KiB cross-core transfer during the 40-us chirp service path.
    unsigned end=s->copy_offset+32;
    if (end>FP2_SLEEP_DETAIL_WORDS) end=FP2_SLEEP_DETAIL_WORDS;
    uint32_t hash=s->copy_hash;
    for (unsigned i=s->copy_offset;i<end;++i) {
        const uint32_t word=p[i];s->words[i]=word;
        hash=(hash^word)*UINT32_C(16777619);
    }
    if (core[FP2_BENCH_SEQUENCE]!=sequence || p[FP2_SLEEP_DETAIL_FRAME]!=frame) return false;
    s->copy_hash=hash;s->copy_offset=end;
    if (end<FP2_SLEEP_DETAIL_WORDS) return false;
    s->copy_offset=0;
    s->words[FP2_SLEEP_DETAIL_WORDS]=hash;
    s->frame=frame;s->captured_ms=now_ms;s->cursor=s->rotation=0;
    s->epoch=(s->epoch+1)&31u;s->valid=true;
    return true;
}

#if defined(FP2_SLEEP_BENCH_VITALS) || defined(FP2_SLEEP_BENCH_PAIR)
static bool fp2_sleep_vital_packet(uint32_t chunk[10]);
#endif

#ifdef FP2_SLEEP_BENCH_SCALAR_STREAM
// Retained for old recordings and differential transport fixtures.
static inline void fp2_mss_sleep_bench_detail(Fp2MssSciA *uart,uint32_t now_ms) {
    if (fp2_mss_sleep_control_quiet(now_ms)) return;
    static uint32_t previous_ms;
    static unsigned tick,bank;
    static uint32_t repeat_value;
    static uint8_t repeat_slot;
    // One packet per tick, instead of eight separately logged header/data
    // packets. Retain capacity for the health/status snapshots and ACKs.
    if (now_ms-previous_ms<3) return;
    // Throttle unsuccessful attempts as well: otherwise an absent/odd DSS
    // snapshot spins cross-core reads on every MSS main-loop iteration.
    previous_ms=now_ms;
    if (!fp2_mss_bench_room(uart,158)) return;
    // Alternate IDs because the installed ESP32 suppresses identical adjacent
    // id/value log lines. One repeated packet survives periodic20%/50% loss
    // in the first scan, without needing several full retransmission scans.
    if (repeat_slot) {
        fp2_mss_bench_say(uart,repeat_slot,repeat_value);repeat_slot=0;return;
    }
    uint8_t slot;unsigned half,epoch;uint32_t word;
    // Alternate 15/17-packet gaps: a periodic logger loss must not erase
    // every path packet. Rotated scans separately decorrelate lost halves.
    const unsigned schedule=tick++&31u;
    if ((schedule==0 || schedule==15) && fp2_sleep_path_valid) {
        half=fp2_sleep_path_cursor+fp2_sleep_path_rotation;
        if (half>=2*(FP2_SLEEP_PATH_TRANSPORT_WORDS+1)) half-=2*(FP2_SLEEP_PATH_TRANSPORT_WORDS+1);
        word=fp2_sleep_stream_path[half/2];epoch=fp2_sleep_path_epoch;
        slot=(uint8_t)(FP2_SLEEP_STREAM_PATH_LO+(half&1u));
        if (++fp2_sleep_path_cursor==2*(FP2_SLEEP_PATH_TRANSPORT_WORDS+1)) {
            fp2_sleep_path_cursor=0;fp2_sleep_path_rotation+=7;
            if (fp2_sleep_path_rotation>=2*(FP2_SLEEP_PATH_TRANSPORT_WORDS+1)) fp2_sleep_path_rotation-=2*(FP2_SLEEP_PATH_TRANSPORT_WORDS+1);
        }
    } else {
        const unsigned selected=bank;bank^=1u;
        if (!fp2_sleep_stream_capture(selected,now_ms)) return;
        Fp2SleepBenchStream *s=fp2_sleep_stream+selected;
        half=s->cursor+s->rotation;
        if (half>=2*FP2_SLEEP_STREAM_WORDS) half-=2*FP2_SLEEP_STREAM_WORDS;
        word=s->words[half/2];epoch=s->epoch;
        slot=(uint8_t)(FP2_SLEEP_STREAM_CLOUD_LO+2*selected+(half&1u));
        if (++s->cursor==2*FP2_SLEEP_STREAM_WORDS) {
            s->cursor=0;s->rotation+=37;
            if (s->rotation>=2*FP2_SLEEP_STREAM_WORDS) s->rotation-=2*FP2_SLEEP_STREAM_WORDS;
        }
    }
    const uint32_t tag=(epoch<<11)|(half/2);
    repeat_value=(tag<<16)|((word>>(16*(half&1u)))&UINT32_C(0xffff));
    repeat_slot=(uint8_t)((slot<FP2_SLEEP_STREAM_CLOUD_LO ? FP2_SLEEP_STREAM_REPEAT_PATH_LO :
        FP2_SLEEP_STREAM_REPEAT_CLOUD_LO+slot-FP2_SLEEP_STREAM_CLOUD_LO)+(slot<FP2_SLEEP_STREAM_CLOUD_LO ? (slot&1u) : 0));
    fp2_mss_bench_say(uart,slot,repeat_value);
}
#else
static inline void fp2_mss_sleep_bench_detail(Fp2MssSciA *uart,uint32_t now_ms) {
    if (fp2_mss_sleep_control_quiet(now_ms)) return;
    static uint32_t previous_ms;
    static unsigned tick,bank;
    static uint8_t sequence,frame[55];
    static size_t repeat_size;
    // <=55 wire bytes/13ms leaves room at115200baud for status and reports.
    // One<=45-byte payload becomes ONE existing ESP32 hex log line. The old
    // two-scalar-halves transport needed four lines per repeated32-bit word.
    if (now_ms-previous_ms<13) return;
    previous_ms=now_ms;
    if (!fp2_mss_bench_room(uart,158)) return;
    if (repeat_size) {
        fp2_mss_scia_queue(uart,frame,repeat_size);repeat_size=0;return;
    }
    unsigned count=7;
    uint32_t chunk[10];
#if defined(FP2_SLEEP_BENCH_VITALS) || defined(FP2_SLEEP_BENCH_PAIR)
    static unsigned vital_slot;
    // Four single SVH1 chunks, then one duplicated detail/path packet.
    // Leave the ordinary scheduler alone during the first minute.
    static bool streaming;
    const bool vital=++vital_slot%5!=0 && fp2_sleep_vital_packet(chunk);
    if (vital) streaming=true;
#else
    const bool vital=false;
#endif
    if (!vital) {
        unsigned *cursor=NULL,*rotation=NULL,total=0;
        uint32_t *words;unsigned epoch,kind;
        const unsigned schedule=tick++&31u;
        bool path=schedule==0 || schedule==15;
#if defined(FP2_SLEEP_BENCH_VITALS) || defined(FP2_SLEEP_BENCH_PAIR)
        // Preserve the minute-path throughput after SVH1 takes two thirds
        // of the octet slots. Both IQ slices remain on a 180 second hold.
        if (streaming) path=schedule%5==0;
#endif
        if (path && fp2_sleep_path_valid) {
            words=fp2_sleep_stream_path;cursor=&fp2_sleep_path_cursor;
            rotation=&fp2_sleep_path_rotation;epoch=fp2_sleep_path_epoch;
            kind=2;total=FP2_SLEEP_PATH_TRANSPORT_WORDS+1;
        } else {
            kind=bank;bank^=1u;
            if (!fp2_sleep_stream_capture(kind,now_ms)) return;
            Fp2SleepBenchStream *s=fp2_sleep_stream+kind;
            words=s->words;cursor=&s->cursor;rotation=&s->rotation;
            epoch=s->epoch;total=FP2_SLEEP_STREAM_WORDS;
        }
        unsigned offset=(*cursor+*rotation)%total;
        count=total-offset;
        if (count>7) count=7;
        if (count>total-*cursor) count=total-*cursor;
        chunk[0]=UINT32_C(0x31425153);
        chunk[1]=offset|(count<<11)|(epoch<<14)|(kind<<19);
        for (unsigned i=0;i<count;++i) chunk[3+i]=words[offset+i];
        *cursor+=count;
        if (*cursor==total) {
            *cursor=0;*rotation=(*rotation+3)%total;
        }
    }
    uint32_t hash=fp2_sleep_stream_hash(chunk,2);
    for (unsigned i=0;i<count;++i) hash=(hash^chunk[3+i])*UINT32_C(16777619);
    chunk[2]=hash;
    // Use the installed logger's0117/octets envelope, deliberately NOT a
    // target snapshot: SQB1 starts with count83, which would require1163
    // target bytes; this declared payload is<=40. The actual ESP32 target
    // decoder rejects it without changing targets (covered by host tests).
    uint8_t payload[45]={1,0x17,6,0,(uint8_t)(12+4*count)};
    for (unsigned i=0;i<3+count;++i)
        for (unsigned j=0;j<4;++j) payload[5+4*i+j]=(uint8_t)(chunk[i]>>(8*j));
    const size_t size=fp2_wire_encode(frame,sizeof(frame),sequence++,5,payload,17+4*count);
    fp2_mss_scia_queue(uart,frame,size);
    if (!vital) repeat_size=size;
}
#endif
#endif
