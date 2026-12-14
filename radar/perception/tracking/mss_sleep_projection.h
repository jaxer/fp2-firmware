#ifndef FP2_MSS_SLEEP_PROJECTION_H
#define FP2_MSS_SLEEP_PROJECTION_H

#include "dss_sleep_range.h"
#include "radar_sleep_runtime.h"

enum { FP2_MSS_SLEEP_PROJECTION_INTERVAL = 15 };

typedef struct {
    uint32_t frames_since_projection;
} Fp2MssSleepHistoryProjection;

// Zero the state at boot. Call after each completed range frame and before
// notifying the DSP. The boot profile uses the fixed "vitalsign 15 300" command.
// On projection, write all 300 frames in the existing range/antenna order,
// retain the newest 285 in the packed history and clear its final 15 frames.
// The two buffers must be disjoint.
bool fp2_mss_sleep_project_history(
    Fp2MssSleepHistoryProjection *state, Fp2DssIq16 history[FP2_DSS_SLEEP_SIGNAL_IQ_PAIRS],
    Fp2DssComplexImRe shared[FP2_DSS_SLEEP_SIGNAL_IQ_PAIRS]);

typedef struct {
    uint16_t next;
    uint16_t samples;
    int16_t center;
} Fp2MssSleepUniformHistory;

// One writer, one sample for EVERY completed physical frame, before shared raw
// IQ is overwritten for a vital frame. Ring storage reuses the existing region.
bool fp2_mss_sleep_uniform_history(Fp2MssSleepHistoryProjection *cadence,
    Fp2MssSleepUniformHistory *ring, Fp2DssIq16 *history,
    Fp2DssComplexImRe *shared, volatile Fp2RadarSleepRuntime *runtime);

#endif
