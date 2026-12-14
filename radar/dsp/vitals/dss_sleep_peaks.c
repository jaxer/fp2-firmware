#include "dss_sleep_peaks.h"

static bool is_local_peak(const float *power, size_t bin) {
    return power[bin] > power[bin - 1] && power[bin] > power[bin + 1];
}

void fp2_dss_sleep_breathing_peaks(const float power[FP2_DSS_SLEEP_BREATHING_BINS],
                                  Fp2DssSleepBreathingPeaks *peaks) {
    Fp2DssSleepBreathingPeaks result = {0};
    for (size_t bin = 1; bin < 20; ++bin) {
        result.band_sum += power[bin];
        if (power[bin] > result.primary_power && is_local_peak(power, bin)) {
            result.primary_power = power[bin];
            result.primary_bin = (uint16_t)bin;
        }
    }
    for (size_t bin = result.primary_bin + 1u; bin < 26; ++bin) {
        if (power[bin] > result.secondary_power && is_local_peak(power, bin)) {
            result.secondary_power = power[bin];
            result.secondary_bin = (uint16_t)bin;
        }
    }
    *peaks = result;
}

size_t fp2_dss_sleep_local_peaks(const float *power, uint16_t lower, uint16_t limit,
                                uint16_t *bins, float *heights, size_t capacity) {
    size_t count = 0;
    for (size_t bin = (size_t)lower + 1u; bin + 1 < limit && count < capacity; ++bin) {
        if (is_local_peak(power, bin)) {
            bins[count] = (uint16_t)bin;
            heights[count] = power[bin];
            ++count;
        }
    }
    return count;
}
