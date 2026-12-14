#ifndef FP2_DSS_SLEEP_SPECTRUM_H
#define FP2_DSS_SLEEP_SPECTRUM_H

#include "dss_doppler.h"

enum {
    FP2_DSS_SLEEP_BREATHING_BINS = 30,
    FP2_DSS_SLEEP_HEARTBEAT_BINS = 150,
};

// Add one range bin's FFT to the accumulated complex spectrum.
void fp2_dss_sleep_spectrum_add(Fp2DssComplex *sum, const Fp2DssComplex *spectrum, size_t bins);

// Write the power of the accumulated spectrum normalized by the 512-point FFT.
void fp2_dss_sleep_spectrum_power(const Fp2DssComplex *sum, float *power, size_t bins);

#endif
