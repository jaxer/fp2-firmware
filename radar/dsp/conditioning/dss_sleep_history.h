#ifndef FP2_DSS_SLEEP_HISTORY_H
#define FP2_DSS_SLEEP_HISTORY_H

#include "dss_sleep_range.h"

#define FP2_DSS_SLEEP_HISTORY_ADDRESS UINT32_C(0x4004e000)
#define FP2_DSS_SLEEP_SHARED_CUBE_ADDRESS UINT32_C(0x20000000)

enum {
    FP2_DSS_SLEEP_BREATH_INTERVAL = 15,
    FP2_DSS_SLEEP_HISTORY_STORAGE = FP2_DSS_SLEEP_SIGNAL_IQ_PAIRS + FP2_DSS_SLEEP_SIGNAL_CELLS,
};

typedef struct {
    uint16_t frame_count;
    uint16_t interval;
} Fp2DssSleepSchedule;

typedef struct {
    uint32_t deposits;
    uint16_t offset;
    uint16_t interval;
} Fp2DssSleepHistory;

// Begin with zero state. Reload the interval on the first frame and when
// the DSP receives an interval update. A true result selects the IQ float
// vital estimator for this frame. A false result selects the range cube.
bool fp2_dss_sleep_vital_due(Fp2DssSleepSchedule *state, bool reload_interval,
                            uint16_t configured_interval);

// Begin with zero state. Append a BPM sample on each range-cube frame.
// The DSP writes one additional IQ16 frame at the end of its deposit
// cycle. The projection uses only the first 300 frames into the float cube.
bool fp2_dss_sleep_deposit_history(Fp2DssSleepHistory *state, uint16_t configured_interval,
                                 Fp2DssIq16 history[FP2_DSS_SLEEP_HISTORY_STORAGE],
                                 const Fp2DssIq16 *cube, int16_t center);

// On every sixteenth frame, project before shifting. Leave the spare
// deposit and the independent deposit cursor untouched.
void fp2_dss_sleep_project_packed(Fp2DssIq16 *packed, Fp2DssComplexImRe *scratch);

#endif
