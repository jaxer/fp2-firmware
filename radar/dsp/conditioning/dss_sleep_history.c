#include "dss_sleep_history.h"

#if !defined(__TMS320C6X__) || defined(__TI_COMPILER_VERSION__)
#include <string.h>
#endif

bool fp2_dss_sleep_vital_due(Fp2DssSleepSchedule *state, bool reload_interval,
                            uint16_t configured_interval)
{
    if (reload_interval) {
        state->interval = configured_interval;
    }

    if (state->frame_count < state->interval) {
        ++state->frame_count;
        return false;
    }

    state->frame_count = 0;
    return true;
}

bool fp2_dss_sleep_deposit_history(Fp2DssSleepHistory *state, uint16_t configured_interval,
                                 Fp2DssIq16 history[FP2_DSS_SLEEP_HISTORY_STORAGE],
                                 const Fp2DssIq16 *cube, int16_t center)
{
    if (state->deposits == 0) {
        if (configured_interval > FP2_DSS_SLEEP_SLOW_TIME_SAMPLES) {
            return false;
        }
        state->interval = configured_interval;
        state->offset = FP2_DSS_SLEEP_SIGNAL_IQ_PAIRS
                        - FP2_DSS_SLEEP_SIGNAL_CELLS * configured_interval;
    }

    const bool stored = fp2_dss_sleep_gather_range(cube, center, history + state->offset);
    if (stored) {
        state->offset += FP2_DSS_SLEEP_SIGNAL_CELLS;
    }

    state->deposits = state->deposits < state->interval ? state->deposits + 1 : 0;
    return stored;
}

void fp2_dss_sleep_project_packed(Fp2DssIq16 *packed, Fp2DssComplexImRe *scratch) {
    enum {
        HISTORY = FP2_DSS_SLEEP_SIGNAL_IQ_PAIRS,
        SHIFT = FP2_DSS_SLEEP_BREATH_INTERVAL * FP2_DSS_SLEEP_SIGNAL_CELLS,
    };
    for (unsigned i = 0; i < HISTORY; ++i) {
        scratch[i].imaginary = (float)packed[i].imaginary;
        scratch[i].real = (float)packed[i].real;
    }
#if defined(__TMS320C6X__) && !defined(__TI_COMPILER_VERSION__)
    // Freestanding GNU emulation has no libc memmove.
    for (unsigned i = 0; i < HISTORY - SHIFT; ++i) packed[i] = packed[i + SHIFT];
    for (unsigned i = HISTORY - SHIFT; i < HISTORY; ++i) packed[i] = (Fp2DssIq16){0};
#else
    memmove(packed, packed + SHIFT, (HISTORY - SHIFT) * sizeof(*packed));
    memset(packed + HISTORY - SHIFT, 0, SHIFT * sizeof(*packed));
#endif
}
