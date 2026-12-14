#include "mss_sleep_projection.h"

#include <string.h>

_Static_assert(sizeof(Fp2DssIq16) == 4, "Packed vital history sample width");
_Static_assert(sizeof(Fp2DssComplexImRe) == 8, "Shared vital history sample width");
_Static_assert(FP2_DSS_SLEEP_SIGNAL_IQ_PAIRS == 18000, "Vital history capacity");

bool fp2_mss_sleep_project_history(
    Fp2MssSleepHistoryProjection *state, Fp2DssIq16 history[FP2_DSS_SLEEP_SIGNAL_IQ_PAIRS],
    Fp2DssComplexImRe shared[FP2_DSS_SLEEP_SIGNAL_IQ_PAIRS]) {
    if (state->frames_since_projection < FP2_MSS_SLEEP_PROJECTION_INTERVAL) {
        ++state->frames_since_projection;
        return false;
    }

    state->frames_since_projection = 0;
    for (unsigned sample = 0; sample < FP2_DSS_SLEEP_SIGNAL_IQ_PAIRS; ++sample) {
        shared[sample].imaginary = (float)history[sample].imaginary;
        shared[sample].real = (float)history[sample].real;
    }

    const unsigned discarded = FP2_MSS_SLEEP_PROJECTION_INTERVAL * FP2_DSS_SLEEP_SIGNAL_CELLS;
    const unsigned retained = FP2_DSS_SLEEP_SIGNAL_IQ_PAIRS - discarded;
    memmove(history, history + discarded, retained * sizeof(*history));
    memset(history + retained, 0, discarded * sizeof(*history));
    return true;
}

bool fp2_mss_sleep_uniform_history(Fp2MssSleepHistoryProjection *cadence,
    Fp2MssSleepUniformHistory *ring, Fp2DssIq16 *history,
    Fp2DssComplexImRe *shared, volatile Fp2RadarSleepRuntime *runtime) {
    const int16_t selected=(int16_t)runtime->range_bin[1];
    const int16_t center=selected>=2 && selected<126 ? selected : 15;
    if (ring->center!=center) {
        memset(history,0,FP2_DSS_SLEEP_SIGNAL_IQ_PAIRS*sizeof(*history));
        ring->next=ring->samples=0;ring->center=center;
    }
    fp2_dss_sleep_gather_sample((const Fp2DssIq16 *)(const void *)shared,center,
        history+ring->next*FP2_DSS_SLEEP_SIGNAL_CELLS);
    if (++ring->next==300) ring->next=0;
    if (ring->samples<300) ++ring->samples;
    runtime->history_frames=ring->samples;
    if (cadence->frames_since_projection<15) {
        ++cadence->frames_since_projection;return false;
    }
    cadence->frames_since_projection=0;
    const unsigned start=ring->next*FP2_DSS_SLEEP_SIGNAL_CELLS;
    const unsigned remaining=FP2_DSS_SLEEP_SIGNAL_IQ_PAIRS-start;
    for (unsigned i=0;i<remaining;++i)
        shared[i]=(Fp2DssComplexImRe){(float)history[start+i].imaginary,(float)history[start+i].real};
    for (unsigned i=0;i<start;++i)
        shared[remaining+i]=(Fp2DssComplexImRe){(float)history[i].imaginary,(float)history[i].real};
    return true;
}
