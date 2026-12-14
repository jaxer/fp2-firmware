#ifndef FP2_DSS_SLEEP_SIGNAL_H
#define FP2_DSS_SLEEP_SIGNAL_H

#include "dss_sleep_spectrum.h"
#include "dss_sleep_waveform.h"
#include "radar_sleep_vitals.h"

enum {
    FP2_DSS_SLEEP_SIGNAL_ANTENNAS = FP2_RADAR_ANTENNAS,
    FP2_DSS_SLEEP_SIGNAL_RANGES = 5,
    FP2_DSS_SLEEP_SIGNAL_CELLS = FP2_DSS_SLEEP_SIGNAL_ANTENNAS * FP2_DSS_SLEEP_SIGNAL_RANGES,
    FP2_DSS_SLEEP_SIGNAL_IQ_PAIRS = FP2_DSS_SLEEP_SLOW_TIME_SAMPLES * FP2_DSS_SLEEP_SIGNAL_CELLS,
    FP2_DSS_SLEEP_DIAGNOSTIC_SAMPLES = FP2_RADAR_SLEEP_TRACE_SAMPLES,
};

typedef struct {
    Fp2DssSleepFilters filters;
    uint32_t zero_pair;
    Fp2DssComplex coefficients[FP2_DSS_SLEEP_FFT_SIZE];
    Fp2DssComplex breathing[FP2_DSS_SLEEP_FFT_SIZE];
    Fp2DssComplex heartbeat[FP2_DSS_SLEEP_FFT_SIZE];
    Fp2DssComplex fft[FP2_DSS_SLEEP_FFT_SIZE];
    Fp2DssComplex breathing_sum[FP2_DSS_SLEEP_BREATHING_BINS];
    Fp2DssComplex heartbeat_sum[FP2_DSS_SLEEP_HEARTBEAT_BINS];
} Fp2DssSleepSignalWorkspace;

typedef struct {
    float breathing_power[FP2_DSS_SLEEP_BREATHING_BINS];
    float heartbeat_power[FP2_DSS_SLEEP_HEARTBEAT_BINS];
    float heartbeat_trace[FP2_DSS_SLEEP_DIAGNOSTIC_SAMPLES];
    float breathing_trace[FP2_DSS_SLEEP_DIAGNOSTIC_SAMPLES];
} Fp2DssSleepSignal;

// Initialize once when acquisition starts. Filter delays persist across calls.
bool fp2_dss_sleep_signal_init(Fp2DssSleepSignalWorkspace *workspace);

// Process one [300 samples][5 ranges][12 antennas] IQ history.
// The workspace, IQ history, and output must be disjoint.
void fp2_dss_sleep_signal(Fp2DssSleepSignalWorkspace *workspace,
                           const Fp2DssComplexImRe iq[FP2_DSS_SLEEP_SIGNAL_IQ_PAIRS],
                           Fp2DssSleepSignal *signal);

#endif
