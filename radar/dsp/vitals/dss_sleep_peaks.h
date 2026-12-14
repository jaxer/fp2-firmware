#ifndef FP2_DSS_SLEEP_PEAKS_H
#define FP2_DSS_SLEEP_PEAKS_H

#include "dss_sleep_spectrum.h"

typedef struct {
    float band_sum;
    float primary_power;
    float secondary_power;
    uint16_t primary_bin;
    uint16_t secondary_bin;
} Fp2DssSleepBreathingPeaks;

// Sum the first breathing band and select the strongest strict local peak there.
// Then select the strongest peak after it through bin 25. An absent peak is zero.
void fp2_dss_sleep_breathing_peaks(const float power[FP2_DSS_SLEEP_BREATHING_BINS],
                                  Fp2DssSleepBreathingPeaks *peaks);

// Return strict local peaks in ascending bin order, with a neighbor on each
// side. Search starts one bin after lower and ends two bins before limit.
size_t fp2_dss_sleep_local_peaks(const float *power, uint16_t lower, uint16_t limit,
                                uint16_t *bins, float *heights, size_t capacity);

#endif
