#ifndef FP2_SLEEP_VITAL_CAPTURE_H
#define FP2_SLEEP_VITAL_CAPTURE_H

// Timing MSS only. One boot prefix, frozen before transmission. The DSS
// overwrites the raw cube on both paths, including on projection frames.
#include <string.h>
#include "mss_sleep_scene.h"
#include "radar_sleep_runtime.h"

enum {
    VITAL_FRAMES = 864, VITAL_SWITCHES = 16, VITAL_MOTION = VITAL_FRAMES + VITAL_SWITCHES,
    VITAL_ROWS = VITAL_MOTION + 8*4,
    VITAL_LOW = 184, VITAL_HIGH = 424, VITAL_WORDS = 77,
    VITAL_CHUNKS = VITAL_WORDS / 7, VITAL_GROUP = 8,
    VITAL_PACKETS = VITAL_ROWS / VITAL_GROUP * (VITAL_GROUP+1) * VITAL_CHUNKS,
    VITAL_RANGES = 38, // 2.2 m / 0.063 m, plus the outer two cells
};
typedef struct { uint32_t w[VITAL_WORDS]; } VitalRow;
_Static_assert(sizeof(VitalRow)==308 && VITAL_ROWS%VITAL_GROUP==0, "SVH1 layout");
#ifdef __arm__
#define VITAL_SEGMENT(name) __attribute__((section(name), aligned(8)))
#else
#define VITAL_SEGMENT(name)
#endif
static VitalRow vital_low[VITAL_LOW] VITAL_SEGMENT(".vital_low");
static VitalRow vital_high[VITAL_HIGH] VITAL_SEGMENT(".vital_high");
static VitalRow vital_bss[VITAL_ROWS-VITAL_LOW-VITAL_HIGH];
static struct {
    uint32_t raw[VITAL_RANGES][12];
    uint16_t tx1[32][8];
    unsigned frames, switches, center, feedback, cloud_frames;
    bool pending, failed;
} vital_capture;

static VitalRow *vital_row(unsigned i) {
    if (i<VITAL_LOW) return vital_low+i;
    if (i<VITAL_LOW+VITAL_HIGH) return vital_high+(i-VITAL_LOW);
    return vital_bss+(i-VITAL_LOW-VITAL_HIGH);
}

// The 1.8 m search and the extended 2.2 m search use bins 3..34
// including peak neighbors. Preserve their exact wrapped TX1 sums and
// current IQ at every 90-cloud-frame boundary (eight decisions in 864
// physical frames). Skip every sixteenth frame just as the DSP does.
static void vital_motion(void) {
    if ((vital_capture.frames+1)%16==0) return;
    const unsigned n=vital_capture.cloud_frames++;
    const bool vote=n && n%90==0;
    for (unsigned group=0;group<4;++group) {
        VitalRow *row=NULL;
        if (vote) {
            row=vital_row(VITAL_MOTION+4*(n/90-1)+group);
            memset(row,0,sizeof(*row));
            row->w[64]=vital_capture.frames+1;
        }
        for (unsigned j=0;j<8;++j) {
            const unsigned r=group*8+j;
            uint16_t *sum=vital_capture.tx1[r];
            const uint32_t *tx1=vital_capture.raw[3+r]+4;
            if (vote) {
                memcpy(row->w+8*j,sum,16);
                memcpy(row->w+8*j+4,tx1,16);
                memcpy(sum,tx1,16);
            } else {
                for (unsigned k=0;k<8;++k)
                    sum[k]+=(uint16_t)(tx1[k/2]>>(16*(k%2)));
            }
        }
        if (vote) row->w[76]=fp2_sleep_stream_hash(row->w,76);
    }
}

// Preserve only chirps 0..2. The current frame's chosen range is unknown
// until the DSP replies. A range change needs both the old and new gather.
void fp2_sleep_vital_input(const volatile uint32_t *cube, const volatile Fp2RadarSleepRuntime *runtime) {
    if (vital_capture.frames==VITAL_FRAMES || vital_capture.failed) return;
    if (vital_capture.pending) vital_capture.failed=true;
    vital_capture.pending=true;
    vital_capture.center=runtime->range_bin[1];
    vital_capture.feedback=(runtime->measurement_gate!=0) | ((uint8_t)runtime->sleep_stage<<1);
    for (unsigned r=0;r<VITAL_RANGES;++r)
        for (unsigned i=0;i<12;++i)
            vital_capture.raw[r][i]=cube[r*144*4+i];
}

static void vital_copy(VitalRow *row, unsigned center) {
    memcpy(row->w,&vital_capture.raw[center-2],60*sizeof(uint32_t));
}

static void fp2_sleep_vital_result(const Fp2MssSleepSceneFrame *frame,
        const Fp2MssSleepSceneResult *result, const Fp2MssSleepVitals *report,
        const volatile Fp2RadarSleepRuntime *runtime) {
    unsigned i=vital_capture.frames;
    if (i==VITAL_FRAMES || vital_capture.failed) return;
    const unsigned center=vital_capture.center, next=runtime->range_bin[1];
    if (!vital_capture.pending || frame->frame_number!=i+1 ||
        center<2 || center>=VITAL_RANGES-2 || next<2 || next>=VITAL_RANGES-2 ||
        (center!=next && vital_capture.switches==VITAL_SWITCHES)) {
        vital_capture.failed=true;
        return;
    }
    vital_capture.pending=false;
    vital_motion();
    VitalRow *row=vital_row(i);
    vital_copy(row,center);
    uint32_t *w=row->w;
    const Fp2MssSleepProcessFrame *p=&result->vital_input;
    w[60]=frame->frame_number;
    w[61]=center | (next<<8) | ((uint32_t)runtime->history_frames<<16);
    w[62]=p->target.dynamic_points | (p->target.static_points<<16);
    memcpy(w+63,&p->target.snr_sum,4);
    memcpy(w+64,&p->target.x,4);
    memcpy(w+65,&p->target.y,4);
    memcpy(w+66,&frame->vitals->breath_deviation,16);
    memcpy(w+70,report,12);
    w[73]=result->processed_target | (p->presence<<1) | (p->inside_padded_bed<<2) |
        ((unsigned)p->in_bed<<8) | (vital_capture.feedback<<16);
    // UV01's selected cell, abrupt-step count and evidence flags.
    memcpy(w+74,frame->vitals->auxiliary+4,4);
    uint32_t abrupt,quality;
    memcpy(&abrupt,frame->vitals->auxiliary+8,4);
    memcpy(&quality,frame->vitals->auxiliary+12,4);
    w[75]=abrupt | (quality<<16);
    w[76]=fp2_sleep_stream_hash(w,76);
    if (center!=next) {
        VitalRow *extra=vital_row(VITAL_FRAMES+vital_capture.switches++);
        memset(extra,0,sizeof(*extra));
        vital_copy(extra,next);
        extra->w[60]=i+1;
        extra->w[76]=fp2_sleep_stream_hash(extra->w,76);
    }
    ++vital_capture.frames;
}

// One parity row per eight frames. Interleave across groups, rotating the
// first packet of each pass to decorrelate periodic log loss. Never send
// stale TCMA for unused switch slots. No recomputation on the frame path.
static bool fp2_sleep_vital_packet(uint32_t chunk[10]) {
    static unsigned cursor, rotation;
    if (vital_capture.frames!=VITAL_FRAMES || vital_capture.failed) return false;
    const unsigned index=(cursor+rotation)%VITAL_PACKETS;
    cursor=(cursor+101)%VITAL_PACKETS; // coprime to 11286
    if (!cursor) rotation=(rotation+17)%VITAL_PACKETS;
    const unsigned part=index%VITAL_CHUNKS, stripe=index/VITAL_CHUNKS;
    const unsigned first=stripe/(VITAL_GROUP+1)*VITAL_GROUP, slot=stripe%(VITAL_GROUP+1);
    const unsigned begin=first+(slot==VITAL_GROUP ? 0 : slot);
    const unsigned end=slot==VITAL_GROUP ? first+VITAL_GROUP : begin+1;
    chunk[0]=UINT32_C(0x31485653); // SVH1
    chunk[1]=index;
    for (unsigned j=0;j<7;++j) chunk[3+j]=0;
    for (unsigned row=begin;row<end;++row) {
        if (row>=VITAL_FRAMES+vital_capture.switches && row<VITAL_MOTION) continue;
        const uint32_t *words=vital_row(row)->w+part*7;
        for (unsigned j=0;j<7;++j) chunk[3+j]^=words[j];
    }
    return true;
}
#endif
