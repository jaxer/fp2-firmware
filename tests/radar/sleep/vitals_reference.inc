// Reference vital-rate stage without timing taps; the instrumented firmware stage must match it bit for bit.
#include "dss_sleep_vitals.h"

_Static_assert(offsetof(Fp2RadarSleepDspVitals, breath_deviation) == 4, "DSP score offset");
_Static_assert(offsetof(Fp2RadarSleepDspVitals, heart_rate) == 12, "DSP rate offset");
_Static_assert(offsetof(Fp2RadarSleepDspVitals, waveforms) == 20, "DSP waveform offset");
_Static_assert(sizeof(Fp2RadarSleepDspVitals) == FP2_RADAR_SLEEP_VITALS_SIZE, "DSP result size");

bool fp2_dss_sleep_vitals_init(Fp2DssSleepVitalState *state) {
    if (state == NULL || !fp2_dss_sleep_signal_init(&state->workspace)) {
        return false;
    }
    state->breathing = (Fp2DssSleepBreathingRate){0};
    state->heartbeat = (Fp2DssSleepHeartbeatRate){0};
    return true;
}

void fp2_dss_sleep_measure_vitals(Fp2DssSleepVitalState *state,
                                  const Fp2DssComplexImRe iq[FP2_DSS_SLEEP_SIGNAL_IQ_PAIRS],
                                  float activity, uint8_t qualifier, Fp2RadarSleepDspVitals *record) {
    fp2_dss_sleep_signal(&state->workspace, iq, &state->signal);

    Fp2DssSleepRate breathing, heartbeat;
    Fp2DssSleepVitalLog log;
    fp2_dss_sleep_vital_log_begin(&log, (char *)record->auxiliary);
    fp2_dss_sleep_breathing_rate_logged(state->signal.breathing_power, activity, qualifier,
                                       &state->breathing, &breathing, &log);
    fp2_dss_sleep_heartbeat_rate_logged(state->signal.heartbeat_power, state->breathing.activity_held,
                                       state->breathing.qualifier, &state->heartbeat, &heartbeat, &log);

    record->breath_deviation = breathing.confidence;
    record->heart_deviation = heartbeat.confidence;
    record->heart_rate = heartbeat.rate;
    record->breath_rate = breathing.rate;
    for (size_t sample = 0; sample < FP2_RADAR_SLEEP_TRACE_SAMPLES; ++sample) {
        record->waveforms[0][sample] = state->signal.heartbeat_trace[sample];
        record->waveforms[1][sample] = state->signal.breathing_trace[sample];
    }
}
