#include "dss_fall_input.h"

#include "dss_math.h"

static inline int16_t remove_background(int16_t sample, int32_t sum, unsigned shift) {
    const uint16_t low = (uint16_t)(sample - (sum >> shift));
    return (int16_t)(low <= INT16_MAX ? low : (int32_t)low - 65536);
}

bool fp2_dss_fall_condition_chirps(const int16_t *samples, uint16_t history_count,
                                    uint16_t chirp_count, int16_t *conditioned) {
    if (samples == NULL || conditioned == NULL || history_count == 0 || chirp_count == 0 ||
        (history_count & (history_count - 1)) != 0) {
        return false;
    }

    unsigned shift = 0;
    for (unsigned count = history_count; count > 1; count >>= 1) {
        ++shift;
    }

    const size_t history_halfwords = (size_t)history_count * 2;
    int32_t first_sum = 0;
    int32_t second_sum = 0;
    for (size_t offset = 0; offset < history_halfwords; offset += 2) {
        first_sum += samples[offset];
        second_sum += samples[offset + 1];
    }

    const int16_t *current = samples + history_halfwords;
    for (size_t offset = 0; offset < (size_t)chirp_count * 2; offset += 2) {
        const int16_t first = current[offset];
        const int16_t second = current[offset + 1];
        conditioned[offset] = remove_background(first, first_sum, shift);
        conditioned[offset + 1] = remove_background(second, second_sum, shift);
        first_sum += (int32_t)first - samples[offset];
        second_sum += (int32_t)second - samples[offset + 1];
    }
    return true;
}

void fp2_dss_fall_add_power(float *restrict power, const Fp2DssFallQ31 *restrict fft, size_t count) {
    for (size_t bin = 0; bin < count; ++bin) {
        const float first = (float)fft[bin].imaginary;
        const float second = (float)fft[bin].real;
        const float antenna_power = first * first + second * second;
        power[bin] += antenna_power;
    }
}

void fp2_dss_fall_magnitude_row(float *restrict output, const float *restrict power, size_t count) {
    for (size_t bin = 0; bin < count; ++bin) {
        const float value = power[bin];
        if (value == 0.0f) {
            output[bin] = 0.0f;
            continue;
        }
        float estimate = inverse_sqrt_estimate(value);
        for (size_t i = 0; i < 2; ++i) {
            const float correction = 0.5f - ((value * estimate) * 0.5f) * estimate;
            estimate += estimate * correction;
        }
        const float product = value * estimate;
        output[bin] = product + product * (0.5f - (product * 0.5f) * estimate);
    }
}
