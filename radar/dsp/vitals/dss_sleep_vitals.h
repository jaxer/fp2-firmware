#ifndef FP2_DSS_SLEEP_VITALS_H
#define FP2_DSS_SLEEP_VITALS_H

#include "dss_sleep_rate.h"
#include "dss_sleep_signal.h"

typedef struct {
    Fp2DssSleepSignalWorkspace workspace;
    Fp2DssSleepSignal signal;
    Fp2DssSleepBreathingRate breathing;
    Fp2DssSleepHeartbeatRate heartbeat;
} Fp2DssSleepVitalState;

bool fp2_dss_sleep_vitals_init(Fp2DssSleepVitalState *state);

// Update the measurements, traces and diagnostics of the existing DPM result.
// The frame task supplies its current target and range headers separately.
void fp2_dss_sleep_measure_vitals(Fp2DssSleepVitalState *state,
                                  const Fp2DssComplexImRe iq[FP2_DSS_SLEEP_SIGNAL_IQ_PAIRS],
                                  float activity, uint8_t qualifier, Fp2RadarSleepDspVitals *record);

// Uniform path: chronological 300-sample history at 70 ms, no dropped frames.
// Uses the same workspace as fp2_dss_sleep_measure_vitals.
void fp2_dss_sleep_measure_uniform_vitals(Fp2DssSleepVitalState *state,
    const Fp2DssComplexImRe iq[FP2_DSS_SLEEP_SIGNAL_IQ_PAIRS],
    float activity, uint8_t qualifier, Fp2RadarSleepDspVitals *record);

// Chronological pulse only. Each RX gets one vote from its strongest cell.
// A short or discontinuous window clears consensus immediately.
void fp2_dss_sleep_cardiac(Fp2DssSleepVitalState *state, const Fp2DssComplexImRe *iq,
    unsigned depth, float activity, uint8_t qualifier, Fp2RadarSleepDspVitals *record);

#endif
