#ifndef FP2_DSS_SLEEP_WAVEFORM_H
#define FP2_DSS_SLEEP_WAVEFORM_H

#include "dss_doppler.h"
#include "dss_sleep_filter.h"

enum {
    FP2_DSS_SLEEP_SLOW_TIME_SAMPLES = 300,
    FP2_DSS_SLEEP_FFT_SIZE = 512,
};

// Prepare both complex FFT inputs for one selected range/antenna cell.
// The samples are equally spaced in the input cube by stride complex pairs.
// Filter delays carry between cells, with a partial clear per cell.
// The wrapped phase and unwrap correction restart at the first sample.
void fp2_dss_sleep_waveforms(Fp2DssSleepFilters *filters, uint32_t *zero_pair,
                              const Fp2DssComplexImRe *iq, size_t stride,
                              Fp2DssComplex breathing[FP2_DSS_SLEEP_FFT_SIZE],
                              Fp2DssComplex heartbeat[FP2_DSS_SLEEP_FFT_SIZE]);

#endif
