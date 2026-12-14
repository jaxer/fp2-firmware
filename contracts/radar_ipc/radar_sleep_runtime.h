#ifndef FP2_RADAR_SLEEP_RUNTIME_H
#define FP2_RADAR_SLEEP_RUNTIME_H

#include <stddef.h>
#include <stdint.h>

#define FP2_MSS_SLEEP_RUNTIME_ADDRESS UINT32_C(0x52087f00)
#define FP2_DSS_SLEEP_RUNTIME_ADDRESS UINT32_C(0x21087f00)

// Vital-history mode, written by the MSS to range_control[1]. Both cores
// must come from the same release.
enum {
    // The MSS projects the packed history that the DSS deposits in MSS RAM.
    FP2_SLEEP_SPLIT_HISTORY = 0,
    // The MSS owns a chronological physical-frame history; history_frames is
    // its valid-sample count and the DSS publishes its selected center in
    // range_bin[1].
    FP2_SLEEP_UNIFORM_HISTORY = 1,
    // The DSS owns the IQ16 history in L3, deposited on the breathing clock
    // (15 of every 16 frames). The MSS supplies the unprojected cube even on
    // the sixteenth frame. The 300 slots include startup padding and
    // range_bin[1] mirrors the selected bin.
    FP2_SLEEP_DSS_HISTORY = 2,
    // Both clocks; the product mode. The MSS gathers chronological pulse IQ
    // before each handoff. The DSS projects breathing IQ over the same
    // scratch after pulse processing.
    FP2_SLEEP_CARDIAC_HISTORY = 3,
};

typedef struct {
    float azimuth[2];
    float range[2];
    float elevation[2];
    float target_id;
    float measurement_gate;
    float sleep_stage;
    uint16_t range_bin[2];
    uint16_t range_control[2];
    uint16_t manual_range;
    uint16_t vital_interval;
    uint16_t history_frames;
#ifdef FP2_SLEEP_BENCH_PAIR
    uint16_t reference_feedback; // low byte activity, high byte stage, in the existing padding
#endif
} Fp2RadarSleepRuntime;

#ifdef FP2_SLEEP_BENCH_PAIR
_Static_assert(sizeof(Fp2RadarSleepRuntime)==52, "Paired sleep timing ABI");
enum { FP2_PAIR_OFFSET=32, FP2_PAIR_BYTES=20 };
#define FP2_PAIR_MAGIC UINT32_C(0x31505653) // SVP1
#endif

_Static_assert(offsetof(Fp2RadarSleepRuntime, range) == 8, "Mode 9 range feedback");
_Static_assert(offsetof(Fp2RadarSleepRuntime, target_id) == 24, "Mode 9 target ID feedback");
_Static_assert(offsetof(Fp2RadarSleepRuntime, measurement_gate) == 28, "Mode 9 vital measurement gate");
_Static_assert(offsetof(Fp2RadarSleepRuntime, sleep_stage) == 32, "Mode 9 sleep stage feedback");
_Static_assert(offsetof(Fp2RadarSleepRuntime, range_bin) == 36, "Mode 9 manual range bins");
_Static_assert(offsetof(Fp2RadarSleepRuntime, range_control) == 40, "Mode 9 range control");
_Static_assert(offsetof(Fp2RadarSleepRuntime, manual_range) == 44, "Mode 9 manual range enable");
_Static_assert(offsetof(Fp2RadarSleepRuntime, vital_interval) == 46, "Mode 9 vital scan interval");
_Static_assert(offsetof(Fp2RadarSleepRuntime, history_frames) == 48, "Mode 9 vital history length");

// Write the initial bank, including the default vital and range settings.
// Run on the MSS before starting the DSP data path.
static inline void fp2_mss_sleep_runtime_init(volatile Fp2RadarSleepRuntime *runtime) {
    for (unsigned i = 0; i < 2; ++i) {
        runtime->azimuth[i] = 0.0f;
        runtime->range[i] = 1.0f;
        runtime->elevation[i] = 0.0f;
        runtime->range_control[i] = 0;
    }
    runtime->target_id = 1.0f;
    runtime->measurement_gate = 0.0f;
    runtime->sleep_stage = 0.0f;
    runtime->range_bin[0] = 21;
    runtime->range_bin[1] = 15;
    runtime->manual_range = 0;
    runtime->vital_interval = 15;
    runtime->history_frames = 300;
#ifdef FP2_SLEEP_BENCH_PAIR
    runtime->reference_feedback = 0;
#endif
}

// The ARM tracker feeds a stable range into the first DSP target and clears
// its manual bin selection. Apply when the range history publishes a change.
static inline void fp2_mss_sleep_runtime_target_range(volatile Fp2RadarSleepRuntime *runtime,
                                                     float range) {
    runtime->azimuth[0] = 0.0f;
    runtime->range[0] = range;
    runtime->elevation[0] = 0.0f;
    runtime->range_bin[0] = 0;
    runtime->manual_range = 0;
    runtime->range_control[0] = 0;
}

#endif
