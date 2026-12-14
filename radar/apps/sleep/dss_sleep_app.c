#define FP2_BENCH_SLEEP_APP 1
#include "dss_bench.h"
#include "mailbox_port.h"
#include "dss_sleep_cloud.h"
#include "dss_fall_angle.h"
#include "dss_sleep_history.h"
#include "dss_sleep_result.h"
#include "dss_sleep_vital_log.h"
#include "dss_sleep_vitals.h"
#include "radar_sleep_runtime.h"
#include "sleep_dpm.h"
#if defined(__TI_COMPILER_VERSION__)
#include <string.h>
#include <c6x.h>
#else
// The freestanding GNU build supplies memset in dss_runtime.c, without libc headers.
void *memset(void *destination, int value, size_t count);
#endif

enum {
    DSS_CLOCK_MHZ = 600,
    FINE_MOTION_CUTOFF = 2,
    BENCHMARK_ROWS = 20,
};

#define MSS_SHARED_CUBE UINT32_C(0x51000000)
#define MSS_DPM_INSTANCE UINT32_C(0xfeedfeed)

typedef struct {
    Fp2RadarMailbox mailbox;
    Fp2DssSleepCloudProfile profile;
    Fp2DssSleepCloud cloud;
    Fp2DssSleepSchedule schedule;
    Fp2DssSleepHistory history;
    union {
        Fp2DssSleepRangeTracker reference;
        Fp2DssSleepWideRangeTracker wide;
    } range;
    Fp2DssSleepVitalState vitals;
    Fp2RadarSleepStatsBuffer stats;
    unsigned benchmark_index;
    bool common_configured;
    bool configured;
    bool running;
} Fp2DssSleepApp;

static Fp2DssSleepApp app;
static Fp2DssSleepVitalState cardiac;
static Fp2RadarSleepDspVitals pulse;
#ifdef FP2_SLEEP_BENCH_PAIR
static Fp2RadarSleepDspVitals before_pulse;
#endif
// The only writer is the DSP. Keep the 301st deposit outside the DMA cubes.
static Fp2DssIq16 packed[FP2_DSS_SLEEP_HISTORY_STORAGE] __attribute__((section(".dss_l3"), aligned(32)));
static Fp2DssSleepCube cube[2] __attribute__((section(".dss_l3.sleep_cube"), aligned(32)));
static Fp2RadarSleepHeatmapBuffer heatmap __attribute__((section(".dss_l3"), aligned(32)));
static Fp2RadarSleepPointBuffer points __attribute__((section(".dss_l3"), aligned(32)));
static Fp2RadarSleepBenchmarks benchmarks[BENCHMARK_ROWS];

static Fp2RadarSleepDspVitals *const vitals_record =
    (Fp2RadarSleepDspVitals *)(uintptr_t)FP2_DSS_SLEEP_VITAL_RESULT_ADDRESS;
static volatile Fp2RadarSleepRuntime *const runtime =
    (volatile Fp2RadarSleepRuntime *)(uintptr_t)FP2_DSS_SLEEP_RUNTIME_ADDRESS;

_Static_assert(sizeof(cube) == 0x90000, "Mode 9 L3 radar cubes");

#ifdef FP2_RADAR_BENCH
volatile uint32_t fp2_dss_bench[FP2_SLEEP_DETAIL_BASE + 2*FP2_SLEEP_DETAIL_WORDS];
void fp2_dss_sleep_trace(unsigned stage, bool begin) {
    static uint32_t started[4];
    if (stage >= 4) return;
    if (begin) started[stage] = fp2_dss_bench_cycles();
    else fp2_dss_bench[FP2_SLEEP_BENCH_WAVEFORMS + stage] += fp2_dss_bench_cycles() - started[stage];
}
#endif

static uint16_t get16(const uint8_t *bytes) {
    return (uint16_t)(bytes[0] | (uint16_t)bytes[1] << 8);
}

static uint32_t get32(const uint8_t *bytes) {
    return (uint32_t)get16(bytes) | (uint32_t)get16(bytes + 2) << 16;
}

static float get_float(const uint8_t *bytes) {
    const union { uint32_t bits; float value; } word = {.bits = get32(bytes)};
    return word.value;
}

static uint32_t dsp_cycles(void) {
#if defined(__TI_COMPILER_VERSION__)
    return TSCL;
#else
    uint32_t cycles;
    __asm__ volatile ("mvc .S2 TSCL,%0" : "=b"(cycles));
    return cycles;
#endif
}

/* L3 is handed between EDMA/MSS and DSP. Invalidation must precede
 * CPU loads; writing back a stale raw line after DMA can destroy RF samples.
 * L2 block operations also cover L1D (TI SPRUFK5A, sections 4.3.6/4.4.3).
 * Split at FFE0 words: larger WC values perform no operation on C674x. */
static void acquire_cube(void) {
    volatile uint32_t *const invalidate=(volatile uint32_t *)(uintptr_t)UINT32_C(0x01844018);
    uint32_t address=(uint32_t)(uintptr_t)cube;
    unsigned remaining=sizeof(cube)/sizeof(uint32_t);
    while (remaining) {
        const unsigned words=remaining>0xffe0u ? 0xffe0u : remaining;
        invalidate[0]=address;
        invalidate[1]=words;
        while (invalidate[1]) { }
        address+=4*words;
        remaining-=words;
    }
}

static void release_shared_data(void) {
    // Complete L1D first, then L2, before exposing a mailbox completion.
    volatile uint32_t *const l1=(volatile uint32_t *)(uintptr_t)UINT32_C(0x01845044);
    volatile uint32_t *const l2=(volatile uint32_t *)(uintptr_t)UINT32_C(0x01845004);
    *l1=1; while (*l1&1u) { }
    *l2=1; while (*l2&1u) { }
}

#ifdef FP2_RADAR_BENCH
static uint32_t mss_taps[2];
static void observe_handoff(uint32_t out[6]) {
    const volatile uint32_t *const raw=(const volatile uint32_t *)(const void *)cube;
    const unsigned reference=(19u*2304u+16u)/4u; // bin 19, TX1/RX0, chirp 1
    out[0]=mss_taps[0];
    out[1]=mss_taps[1];
    out[2]=raw[0];
    out[3]=raw[reference];
    acquire_cube();
    out[4]=raw[0];
    out[5]=raw[reference];
}
#endif

static void reset_frame_state(void) {
    memset(&app.schedule, 0, sizeof(app.schedule));
    memset(&app.history, 0, sizeof(app.history));
    memset(&app.range, 0, sizeof(app.range));
    memset(&app.stats, 0, sizeof(app.stats));
    app.benchmark_index = 0;
    app.cloud.frames = 0;
    // Large compound zero literals make cl6x allocate a 110-KiB constant
    // source in L2. Use the RTS zero fill instead; stored field bits are zero.
    memset(&points, 0, sizeof(points));
    points.heatmap_cells = FP2_RADAR_SLEEP_HEATMAP_ANGLES * FP2_RADAR_SLEEP_HEATMAP_RANGES;
    points.heatmap_address = (uintptr_t)&heatmap;
    memset(&heatmap, 0, sizeof(heatmap));
    memset(vitals_record, 0, sizeof(*vitals_record));
}

static bool configure_subframe(const uint8_t *data) {
    if (!app.common_configured || !fp2_sleep_dpm_has_subframe_memory(data) ||
        get16(data + 0x20) != FP2_DSS_SLEEP_CAPON_LOOPS || get16(data + 0x28) != 2 || data[0xfc] != 1) {
        return false;
    }

    const uint16_t positive_phase = get16(data + 0x2a);
    const uint16_t negative_phase = get16(data + 0x2c);
    if (get16(data + 0xfe) != FP2_DSS_SLEEP_FINE_HISTORY_FRAMES ||
        get16(data + 0x100) != FP2_DSS_SLEEP_FINE_PERIOD ||
        positive_phase >= 3 || negative_phase >= 3 || positive_phase == negative_phase) {
        return false;
    }

    app.profile = (Fp2DssSleepCloudProfile){
        .range_step = get_float(data + 0x5c) * ((float)get16(data + 0x1c) / FP2_RADAR_SLEEP_HEATMAP_RANGES),
        .velocity_step = get_float(data + 0x60) * (FP2_DSS_SLEEP_CAPON_LOOPS / (float)FP2_DSS_SLEEP_DOPPLER_BINS),
        .stationary_bins = FINE_MOTION_CUTOFF,
        .positive_phase = positive_phase,
        .negative_phase = negative_phase,
    };
    Fp2RadarPhaseCalibration phase = {0};
    for (unsigned antenna = 0; antenna < FP2_RADAR_ANTENNAS; ++antenna) {
        phase.pairs[antenna].real = get_float(data + 0x118 + 8 * antenna);
        phase.pairs[antenna].imaginary = get_float(data + 0x11c + 8 * antenna);
    }
    return app.profile.range_step > 0.0f && fp2_dss_sleep_cloud_init(&app.cloud, &phase);
}

static void handle_control(const Fp2SleepDpmRequest *request) {
    int32_t status = 0;
    switch (request->operation) {
    case FP2_SLEEP_DPM_IOCTL:
        if (request->command == FP2_SLEEP_DPM_DSS_COMMON) {
            app.common_configured = request->data[0] == 1;
            status = app.common_configured ? 0 : -1;
        } else if (request->command == FP2_SLEEP_DPM_DSS_SUBFRAME) {
            app.configured = configure_subframe(request->data);
            status = app.configured ? 0 : -1;
        } else {
            return;
        }
        break;
    case FP2_SLEEP_DPM_START:
        if (app.configured && !app.running && fp2_dss_sleep_vitals_init(&app.vitals)) {
            if (!fp2_dss_sleep_vitals_init(&cardiac)) {
                status=-1;
                break;
            }
#ifdef FP2_SLEEP_BENCH_PAIR
            memset(&before_pulse,0,sizeof(before_pulse));
#endif
            memset(packed,0,sizeof(packed));
            reset_frame_state();
            app.running = true;
        } else {
            status = -1;
        }
        break;
    case FP2_SLEEP_DPM_STOP:
        app.running = false;
        break;
    }
    while (!fp2_dss_sleep_dpm_reply(&app.mailbox, request, status)) {
    }
}

static bool is_range_frame(const uint8_t *packet) {
    return get32(packet) == 7 && get32(packet + 4) == 2 && get32(packet + 8) == MSS_DPM_INSTANCE &&
           get32(packet + 12) == 28 && get32(packet + 16) == 0 && get32(packet + 20) == MSS_SHARED_CUBE &&
           get32(packet + 32) == sizeof(cube);
}

static void process_frame(void) {
#ifdef FP2_RADAR_BENCH
    const uint32_t handoff_started=dsp_cycles();
    uint32_t taps[6];
    observe_handoff(taps);
#else
    acquire_cube();
#endif
#ifdef FP2_RADAR_BENCH
    const uint32_t handoff_cycles=dsp_cycles()-handoff_started;
    fp2_dss_mode_begin(FP2_MODE_CLOUD, FP2_BENCH_SLEEP_BUDGET_CYCLES);
    fp2_dss_bench[FP2_SLEEP_BENCH_HANDOFF]=handoff_cycles;
    fp2_dss_bench[FP2_SLEEP_BENCH_OBSERVATION]=0;
    fp2_dss_bench[FP2_SLEEP_BENCH_FLUSH]=0;
    const uint32_t bench_started_frame=handoff_started;
#endif
    app.stats.frame_started_cycles = dsp_cycles();
    uint32_t worker_started;
    const uint16_t interval = runtime->vital_interval;
    const bool hybrid=runtime->range_control[1]==FP2_SLEEP_CARDIAC_HISTORY;
    if (fp2_dss_sleep_vital_due(&app.schedule, app.stats.frame_number == 0, interval)) {
#ifdef FP2_RADAR_BENCH
        fp2_dss_bench[FP2_MODE_FRAME_CLASS] = FP2_MODE_VITAL;
#endif
        const Fp2DssComplexImRe *iq = (const Fp2DssComplexImRe *)(const void *)&cube[0];
        worker_started = dsp_cycles();
        if (runtime->range_control[1]==FP2_SLEEP_UNIFORM_HISTORY) {
            if (runtime->history_frames==300) {
                fp2_dss_sleep_measure_uniform_vitals(&app.vitals,iq,runtime->measurement_gate,
                    (uint8_t)runtime->sleep_stage,vitals_record);
            } else {
                vitals_record->heart_rate=vitals_record->breath_rate=0;
                vitals_record->heart_deviation=vitals_record->breath_deviation=0;
                app.vitals.breathing.samples=app.vitals.heartbeat.bin_count=0;
            }
        } else {
            // Consume chronological samples before reusing cube 0. The
            // breathing estimator has private filter and smoothing state.
            if (hybrid)
                fp2_dss_sleep_cardiac(&cardiac,iq,runtime->history_frames,runtime->measurement_gate,
                                      (uint8_t)runtime->sleep_stage,&pulse);
            if (hybrid || runtime->range_control[1]==FP2_SLEEP_DSS_HISTORY)
                fp2_dss_sleep_project_packed(packed,(Fp2DssComplexImRe *)(void *)&cube[0]);
            fp2_dss_sleep_measure_vitals(&app.vitals,iq,runtime->measurement_gate,
                (uint8_t)runtime->sleep_stage,vitals_record);
        }
        if (hybrid) {
#ifdef FP2_SLEEP_BENCH_PAIR
            memcpy(&before_pulse,vitals_record,FP2_PAIR_BYTES);
#endif
            vitals_record->heart_rate=pulse.heart_rate;
            vitals_record->heart_deviation=pulse.heart_deviation;
        }
    } else {
        FP2_BENCH_BEGIN(history);
        const Fp2DssIq16 *raw = cube[0][0];
        const float x = runtime->azimuth[0];
        const float y = runtime->range[0];
        const float z = runtime->elevation[0];
        const float distance = fp2_dss_fall_angle_score((x * x + y * y) + z * z);
        const int16_t range = hybrid
            ? fp2_dss_sleep_track_wide_range(&app.range.wide,raw,app.profile.range_step,distance,
                runtime->manual_range!=0,(int16_t)runtime->range_bin[0])
            : runtime->range_control[1]==FP2_SLEEP_UNIFORM_HISTORY
            ? fp2_dss_sleep_track_uniform_range(&app.range.reference,raw,app.profile.range_step,distance,
                runtime->manual_range!=0,(int16_t)runtime->range_bin[0])
            : fp2_dss_sleep_track_range(&app.range.reference,raw,app.profile.range_step,distance,
                runtime->manual_range!=0,(int16_t)runtime->range_bin[0]);
        if (hybrid && (runtime->history_frames<300 || runtime->range_bin[1]!=(uint16_t)range)) {
            cardiac.heartbeat.bin_count=0;
            vitals_record->heart_rate=vitals_record->heart_deviation=0;
        }
        if (app.history.deposits == 0) {
            vitals_record->target_id = fp2_dss_sleep_vital_header(runtime->target_id);
        }
        vitals_record->range_bin = (uint16_t)range;
        if (runtime->range_control[1]==FP2_SLEEP_UNIFORM_HISTORY) {
            /* MSS starts a new ring after a range change. Never publish the
             * previous person's rate while that new history is filling. */
            if (runtime->history_frames<300 || runtime->range_bin[1]!=(uint16_t)range) {
                vitals_record->heart_rate=vitals_record->breath_rate=0;
                vitals_record->heart_deviation=vitals_record->breath_deviation=0;
                app.vitals.breathing.samples=app.vitals.heartbeat.bin_count=0;
            }
            runtime->range_bin[1]=(uint16_t)range;
        }
        else if (hybrid || runtime->range_control[1]==FP2_SLEEP_DSS_HISTORY) {
            fp2_dss_sleep_deposit_history(&app.history,FP2_DSS_SLEEP_BREATH_INTERVAL,packed,raw,range);
            runtime->range_bin[1]=(uint16_t)range;
        } else fp2_dss_sleep_deposit_history(&app.history,interval,
            (Fp2DssIq16 *)(uintptr_t)FP2_DSS_SLEEP_HISTORY_ADDRESS,raw,range);
        FP2_BENCH_END(history, FP2_SLEEP_BENCH_HISTORY);
        if (++app.benchmark_index == BENCHMARK_ROWS) {
            app.benchmark_index = 0;
        }
        Fp2RadarSleepBenchmarks *const row = &benchmarks[app.benchmark_index];
        worker_started = dsp_cycles();
#ifdef FP2_RADAR_BENCH
        for (unsigned i=0;i<6;++i)
            fp2_dss_bench[FP2_BENCH_WORDS+FP2_SLEEP_OBS_MSS_HEAD+i]=taps[i];
#endif
        fp2_dss_sleep_cloud(&app.cloud, &app.profile, cube, &heatmap, &points.cloud, row);
        points.cloud.benchmark_address = (uintptr_t)row;
        app.stats.timing.dynamic_points = row->dynamic_points;
        app.stats.timing.dynamic_heatmap_cycles = row->dynamic_heatmap_cycles;
        app.stats.timing.dynamic_detection_cycles = row->dynamic_detection_cycles;
        app.stats.timing.dynamic_angle_doppler_cycles = row->dynamic_angle_doppler_cycles;
    }

#ifdef FP2_SLEEP_BENCH_PAIR
    // Heart is not a classifier or feedback input. Keep the pre-substitution
    // snapshot for the second MSS report clock, including on cloud frames.
    before_pulse.range_bin=vitals_record->range_bin;
    before_pulse.target_id=vitals_record->target_id;
    uint8_t *pair=vitals_record->auxiliary+FP2_PAIR_OFFSET;
    const uint32_t tag=FP2_PAIR_MAGIC;
    memcpy(pair,&tag,4);
    memcpy(pair+4,&before_pulse,FP2_PAIR_BYTES);
    pair[4+FP2_PAIR_BYTES]=app.vitals.breathing.activity_held;
#endif
    ++app.stats.frame_number;
    app.stats.frame_finished_cycles = dsp_cycles();
    app.stats.processing_microseconds = (app.stats.frame_finished_cycles - worker_started) / DSS_CLOCK_MHZ;
    app.stats.frame_microseconds = (app.stats.frame_finished_cycles - app.stats.frame_started_cycles) / DSS_CLOCK_MHZ;
    const Fp2DssSleepResult result = {
        .points = (uintptr_t)&points, .stats = (uintptr_t)&app.stats, .vitals = (uintptr_t)vitals_record,
    };
    FP2_BENCH_BEGIN(flush);
    release_shared_data();
    FP2_BENCH_END(flush, FP2_SLEEP_BENCH_FLUSH);
    FP2_BENCH_BEGIN(publish);
    while (!fp2_dss_sleep_publish_result(&app.mailbox, &result)) {
    }
    FP2_BENCH_END(publish, FP2_SLEEP_BENCH_PUBLISH);
#ifdef FP2_RADAR_BENCH
    fp2_dss_mode_finish(app.stats.frame_number, bench_started_frame);
#endif
}

void fp2_dss_main(void) {
#ifdef FP2_RADAR_BENCH
    fp2_dss_bench[FP2_BENCH_MAGIC] = FP2_RADAR_BENCH_EXPECTED_MAGIC;
#endif
    release_shared_data();
    // L3 contains the cube and repeatedly scanned heatmap. The initial global
    // writeback/invalidation precedes MAR32; acquire_cube invalidates incoming
    // DMA data each frame, and release_shared_data publishes dirty outputs.
    // Leave HSRAM/configuration and peripheral aliases uncached.
    volatile uint32_t *const l3_mar=(volatile uint32_t *)(uintptr_t)UINT32_C(0x01848080);
    *l3_mar |= 1u;
    fp2_radar_mailbox_init(&app.mailbox, FP2_RADAR_DSS);
    volatile uint32_t *const spare = (volatile uint32_t *)(uintptr_t)FP2_SLEEP_DPM_DSS_SPARE1;
    fp2_sleep_dpm_signal(spare, FP2_RADAR_DSS);
    while (!fp2_sleep_dpm_peer_ready(spare, FP2_RADAR_DSS)) {
    }
#if defined(__TI_COMPILER_VERSION__)
    TSCL = 0;
#else
    __asm__ volatile ("mvc .S2 %0,TSCL" :: "b"(0));
#endif
    for (;;) {
        uint8_t channel;
        if (!fp2_radar_mailbox_next_channel(&app.mailbox, &channel)) {
            continue;
        }
        uint8_t payload[FP2_SLEEP_DPM_RESPONSE_BYTES];
        const size_t size = channel == FP2_SLEEP_DPM_CHANNEL ? sizeof(payload) : 1;
        if (!fp2_radar_mailbox_receive(&app.mailbox, payload, size) || channel != FP2_SLEEP_DPM_CHANNEL) {
            continue;
        }
        Fp2SleepDpmRequest request;
        const uint32_t body_size = get32(payload + 12);
        if (body_size <= size - FP2_SLEEP_DPM_HEADER_BYTES &&
            fp2_sleep_dpm_decode_request(&request, payload, FP2_SLEEP_DPM_HEADER_BYTES + body_size)) {
            handle_control(&request);
        } else if (app.running && is_range_frame(payload)) {
            FP2_BENCH_COUNT(FP2_BENCH_FRAME_STARTS);
#ifdef FP2_RADAR_BENCH
            mss_taps[0]=get32(payload+24);
            mss_taps[1]=get32(payload+28);
#endif
            process_frame();
        }
    }
}
