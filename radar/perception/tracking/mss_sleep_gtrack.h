#ifndef FP2_RADAR_MSS_SLEEP_GTRACK_H
#define FP2_RADAR_MSS_SLEEP_GTRACK_H

#include "mss_sleep_tracking.h"

#include <ti/alg/gtrack/gtrack.h>

enum {
    FP2_MSS_SLEEP_GTRACK_POINTS = 800,
    FP2_MSS_SLEEP_GTRACK_ARENA_BYTES = 12 * 1024,
};

typedef struct {
    uint32_t id;
    float position[3];
    float velocity[3];
    float acceleration[3];
    float covariance[16];
    float gain;
    float confidence;
} Fp2MssSleepGtrackTarget;

typedef struct {
    Fp2MssSleepGtrackTarget target;
    uint8_t point_index[FP2_MSS_SLEEP_GTRACK_POINTS];
    uint16_t target_count;
    uint16_t point_count;
    uint8_t presence;
    uint8_t bank;
} Fp2MssSleepGtrackReport;

typedef struct {
    void *handle;
    size_t arena_used;
    uint8_t next_bank;
    _Alignas(max_align_t) uint8_t arena[FP2_MSS_SLEEP_GTRACK_ARENA_BYTES];
    GTRACK_measurementPoint measurements[FP2_MSS_SLEEP_GTRACK_POINTS];
    Fp2MssSleepGtrackReport report[2];
} Fp2MssSleepGtrack;

// Initialize or reset from the mode 9 ARM boot profile. Use the same task
// for tracker initialization and steps. The state must stay at its address.
bool fp2_mss_sleep_gtrack_init(Fp2MssSleepGtrack *state);

// Advance one tracker frame. The report is valid through the next call.
// A rejected target clears target_count, point_count and presence.
const Fp2MssSleepGtrackReport *fp2_mss_sleep_gtrack_step(Fp2MssSleepGtrack *state,
                                                       const Fp2MssSleepPolarPoint *points,
                                                       const Fp2MssSleepPointQuality *quality, size_t count);

#endif
