#ifndef FP2_MSS_SLEEP_PAIR_H
#define FP2_MSS_SLEEP_PAIR_H

// Timing build only. One cloud and tracker, independent vital classifiers,
// feedback and report clocks. Only the reference reports go to the host.
#include <string.h>
#include "mss_sleep_scene.h"
#include "radar_sleep_runtime.h"

typedef struct {
    Fp2MssSleepProcessState current;
    Fp2MssSleepDspVitals reference;
    Fp2MssSleepVitals wire[2];
    bool sent[2];
    bool valid;
    Fp2MssSleepReportEmit emit;
} Fp2SleepPair;

static Fp2SleepPair pair;

static void pair_save(unsigned arm, uint8_t op, const uint8_t *data, size_t size) {
    if (op==5 && size==17 && data[0]==1 && data[1]==0x59) {
        memcpy(&pair.wire[arm],data+5,12);
        pair.sent[arm]=true;
    }
}

static void pair_reference(void *context, uint8_t op, const uint8_t *data, size_t size) {
    pair_save(0,op,data,size);
    pair.emit(context,op,data,size);
}

static void pair_current(void *context, uint8_t op, const uint8_t *data, size_t size) {
    (void)context;
    pair_save(1,op,data,size);
}

static void pair_begin(Fp2MssSleepSceneFrame *frame, Fp2MssSleepScenePort *port) {
    const uint8_t *src=frame->vitals->auxiliary+FP2_PAIR_OFFSET;
    uint32_t tag;
    memcpy(&tag,src,4);
    pair.valid=tag==FP2_PAIR_MAGIC;
    if (!pair.valid) return;
    if (frame->frame_number==1) fp2_mss_sleep_process_init(&pair.current);
    memcpy(&pair.reference,src+4,FP2_PAIR_BYTES);
    frame->vitals=&pair.reference;
    pair.sent[0]=pair.sent[1]=false;
    pair.emit=port->report;
    port->report=pair_reference;
}

#ifdef FP2_RADAR_BENCH
// SGA1. Save a replayable decision every 16 frames. A falling edge
// preempts the periodic sample and survives the clearing of tracker state.
// Send one 28-byte fragment per frame, twice, through the same bounded
// octet logger as SVP2. No access to shared RF buffers or the IQ recorder.
static void pair_gate(uint32_t frame, const Fp2MssSleepScene *scene, uint8_t mode, void *context) {
    typedef struct {
        Fp2MssSleepArea before;
        float variation, threshold, active, below, stable;
        uint16_t absence, acquired_frames, inside, outside, near_points;
        uint8_t flags, mode, evidence, bed;
        uint16_t last_absence;
        uint32_t checksum;
    } Snapshot;
    _Static_assert(sizeof(Snapshot)==168 && sizeof(Fp2MssSleepArea)==128, "SGA1 layout");
    static Snapshot saved;
    static uint32_t first;
    static unsigned remaining;
    const Fp2MssSleepPresence *p=&scene->presence;
    const bool lost=scene->gate.locked && !p->tracker_locked;
    if (lost || (!remaining && frame%16==0)) {
        first=frame;
        saved.before=scene->gate.before;
        saved.variation=scene->area.variation;
        saved.threshold=scene->area.threshold;
        saved.active=scene->area.active_frames;
        saved.below=scene->area.below_threshold;
        saved.stable=scene->area.stable_frames;
        saved.absence=scene->gate.absence;
        saved.acquired_frames=scene->gate.acquired_frames;
        saved.inside=scene->gate.inside;
        saved.outside=scene->gate.outside;
        saved.near_points=scene->gate.near_points;
        saved.flags=scene->gate.locked | (scene->gate.present<<1) | (scene->gate.after_bed<<2) |
            (scene->gate.after_timeout<<3) | (scene->area.presence<<4) | (p->tracker_locked<<5) |
            (p->presence<<6) | (scene->ever_acquired_target<<7);
        saved.mode=mode;
        saved.evidence=scene->gate.departure_evidence;
        saved.bed=p->bed_status;
        saved.last_absence=p->last_absence_frames;
        uint32_t hash=first;
        for (unsigned i=0;i<sizeof(saved)-4;++i)
            hash=(hash^((const uint8_t *)&saved)[i])*UINT32_C(16777619);
        saved.checksum=hash;
        remaining=12;
    }
    if (!remaining) return;
    const uint32_t part=(12-remaining--)%6;
    uint8_t packet[45]={1,0x17,6,0,40,'S','G','A','1'};
    memcpy(packet+9,&first,4);
    memcpy(packet+13,&part,4);
    memcpy(packet+17,(const uint8_t *)&saved+28*part,28);
    pair.emit(context,5,packet,sizeof(packet));
}
#endif

static void pair_finish(const Fp2MssSleepSceneFrame *frame, const Fp2MssSleepDspVitals *current,
        const Fp2MssSleepSceneResult *output, const Fp2MssSleepSceneSettings *settings,
        const Fp2MssSleepScenePort *port, const Fp2MssSleepScene *scene,
        volatile Fp2RadarSleepRuntime *runtime) {
    if (!pair.valid) return;
    if (output->processed_target) {
        fp2_mss_sleep_process_frame(&pair.current,&settings->reports,&output->vital_input,
            current,sizeof(*current),pair_current,NULL);
        runtime->reference_feedback=(uint16_t)((output->measurement_gate!=0) | ((uint16_t)output->sleep_stage<<8));
        runtime->measurement_gate=pair.current.dsp_measurement_gate;
        runtime->sleep_stage=pair.current.dsp_sleep_stage;
    } else {
        const Fp2MssSleepReportFrame idle={.in_bed=scene->presence.bed_status};
        fp2_mss_sleep_report_frame(&pair.current.reports,&settings->reports,&idle,pair_current,NULL);
    }
#ifdef FP2_RADAR_BENCH
    pair_gate(frame->frame_number,scene,settings->reporting_mode,port->context);
#endif
    // One snapshot per projection plus asynchronous report edges. Sent bits
    // distinguish an emitted packet from an intermediate classifier state.
    if (frame->frame_number%16 && !pair.sent[0] && !pair.sent[1]) return;
    uint8_t packet[45]={1,0x17,6,0,40,'S','V','P',
#ifdef FP2_RADAR_BENCH
        '2'
#else
        '1' // Host replay of an SVH1 stream supplies the uniform estimates.
#endif
    };
    memcpy(packet+9,&frame->frame_number,4);
    packet[13]=pair.sent[0] | (pair.sent[1]<<1) | (scene->presence.tracker_locked<<2) |
        (scene->presence.presence<<3) | (scene->presence.bed_status<<4) |
        ((runtime->reference_feedback&1)<<5) | ((current->auxiliary[FP2_PAIR_OFFSET+4+FP2_PAIR_BYTES]!=0)<<6) |
        (output->vital_input.inside_padded_bed<<7);
    packet[14]=current->range_bin;
    memcpy(packet+15,(const void *)&runtime->history_frames,2);
    memcpy(packet+17,pair.sent[0] ? &pair.wire[0] : &scene->processing.last_vitals,12);
    memcpy(packet+29,pair.sent[1] ? &pair.wire[1] : &pair.current.last_vitals,12);
    const int16_t x=(int16_t)(output->vital_input.target.x*100.0f);
    const int16_t y=(int16_t)(output->vital_input.target.y*100.0f);
    memcpy(packet+41,&x,2);
    memcpy(packet+43,&y,2);
    pair.emit(port->context,5,packet,sizeof(packet));
}

#ifdef FP2_RADAR_BENCH
// SVQ1 freezes 120.96 s of the exact chronological estimator input. Each
// 252-byte row is nine whole transport chunks. Reuse the two SVH1 staging
// regions and the unused end of lower TCMA in this mutually exclusive build.
enum { QUIET_FRAMES=1728, QUIET_WORDS=63, QUIET_PARTS=10, QUIET_GROUP=8,
       QUIET_PACKETS=QUIET_FRAMES/QUIET_GROUP*(QUIET_GROUP+1)*QUIET_PARTS };
typedef struct { uint32_t word[QUIET_WORDS]; } QuietRow;
#ifdef __arm__
#define QUIET_MEMORY(name) __attribute__((section(name), aligned(8)))
#else
#define QUIET_MEMORY(name)
#endif
// Ten chunks per row. Keep SVQ1 intact and send one SVT1 chunk
// independently so a lost tracker trace cannot spoil the primary replay.
typedef struct { uint32_t rx[4]; } TrackerRow;
static struct {
    QuietRow primary[656];
    TrackerRow tracker[800];
} quiet_code_tail QUIET_MEMORY(".quiet");
static TrackerRow tracker_ram[QUIET_FRAMES-800];
static unsigned tracker_bin;

static TrackerRow *tracker_row(unsigned i) {
    return i<800 ? quiet_code_tail.tracker+i : tracker_ram+i-800;
}
static QuietRow quiet_low[224] QUIET_MEMORY(".vital_low");
static QuietRow quiet_high[512] QUIET_MEMORY(".vital_high");
static QuietRow quiet_ram[QUIET_FRAMES-656-224-512];
static unsigned quiet_count;
static bool quiet_armed;

static QuietRow *quiet_row(unsigned i) {
    if (i<656) return quiet_code_tail.primary+i;
    if (i<880) return quiet_low+(i-656);
    if (i<1392) return quiet_high+(i-880);
    return quiet_ram+(i-1392);
}

void fp2_sleep_quiet_arm(void) {
    quiet_armed=true;
}

// Independent observer only. The MSS publishes a stable planar distance
// below 2 m (initial fallback 1 m). Use the nearest bin at the sleep
// subframe spacing from mss_sleep_dpm_config.c, padded from 96 to 128.
void fp2_sleep_tracker_sample(const volatile uint32_t *cube, float distance) {
    if (!quiet_armed || quiet_count==QUIET_FRAMES) return;
    const float step=0x1.592488p-4f*(96.0f/128.0f);
    tracker_bin=distance>=0.2f && distance<2.0f ? (unsigned)(distance/step+0.5f) : 16;
    TrackerRow *row=tracker_row(quiet_count);
    for (unsigned rx=0;rx<4;++rx)
        row->rx[rx]=cube[tracker_bin*144*4+4+rx]; // first TX1, physical RX order
}

void fp2_sleep_quiet_sample(const Fp2DssIq16 *sample, const volatile Fp2RadarSleepRuntime *runtime) {
    static uint32_t frame;
    ++frame;
    if (!quiet_armed || quiet_count==QUIET_FRAMES) return;
    uint32_t *w=quiet_row(quiet_count++)->word;
    memcpy(w,sample,60*sizeof(uint32_t));
    w[60]=frame;
    w[61]=runtime->range_bin[1] | ((uint32_t)runtime->history_frames<<8) |
        ((uint32_t)runtime->sleep_stage<<18) | ((uint32_t)(runtime->measurement_gate!=0)<<26) |
        ((tracker_bin-1u)<<27); // 1..32
    w[62]=fp2_sleep_stream_hash(w,62);
}

static bool fp2_sleep_vital_packet(uint32_t chunk[10]) {
    static unsigned cursor, rotation;
    if (quiet_count!=QUIET_FRAMES) return false;
    const unsigned index=(cursor+rotation)%QUIET_PACKETS;
    cursor=(cursor+101)%QUIET_PACKETS;
    if (!cursor) rotation=(rotation+17)%QUIET_PACKETS;
    const unsigned stripe=index/QUIET_PARTS, part=index%QUIET_PARTS;
    const unsigned first=stripe/(QUIET_GROUP+1)*QUIET_GROUP, slot=stripe%(QUIET_GROUP+1);
    const unsigned start=first+(slot==QUIET_GROUP ? 0 : slot);
    const unsigned end=slot==QUIET_GROUP ? first+QUIET_GROUP : start+1;
    const bool tracked=part==9;
    chunk[0]=tracked ? UINT32_C(0x31545653) : UINT32_C(0x31515653); // SVT1 / SVQ1
    chunk[1]=tracked ? stripe : stripe*9+part;
    for (unsigned j=0;j<7;++j) chunk[3+j]=0;
    for (unsigned i=start;i<end;++i) {
        const uint32_t *row=quiet_row(i)->word;
        if (tracked) {
            for (unsigned j=0;j<4;++j) chunk[3+j]^=tracker_row(i)->rx[j];
            // Bind to the exact primary row, including its frame, bin and checksum.
            for (unsigned j=0;j<3;++j) chunk[7+j]^=row[60+j];
        } else {
            for (unsigned j=0;j<7;++j) chunk[3+j]^=row[7*part+j];
        }
    }
    return true;
}
#endif
#endif
