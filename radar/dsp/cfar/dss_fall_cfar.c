#include "dss_fall_cfar.h"

enum { BINS = FP2_DSS_FALL_INPUT_WIDTH };

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(signed_word)
#pragma FUNC_ALWAYS_INLINE(absolute_word)
#endif
static inline int32_t signed_word(uint32_t word) {
    return (int32_t)(word & INT32_MAX) + ((word >> 31) != 0 ? INT32_MIN : 0);
}

static inline uint32_t absolute_word(int32_t sample) {
    if (sample == INT32_MIN) {
        return INT32_MAX;
    }
    return (uint32_t)(sample < 0 ? -sample : sample);
}

void fp2_dss_fall_cfar_magnitudes(const Fp2DssFallQ31 spectrum[BINS], int32_t magnitudes[BINS]) {
    for (unsigned bin = 0; bin < BINS; ++bin) {
        const Fp2DssFallQ31 sample = spectrum[bin ^ (BINS / 2)];
        const uint32_t imaginary = absolute_word(sample.imaginary);
        const uint32_t real = absolute_word(sample.real);
        const uint32_t larger = imaginary > real ? imaginary : real;
        const uint32_t smaller = imaginary > real ? real : imaginary;
        magnitudes[bin] = signed_word(larger + ((3 * smaller) >> 3));
    }
}

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(integral_at)
#pragma FUNC_ALWAYS_INLINE(rectangle)
#endif
static inline uint32_t integral_at(const uint32_t *integral, int rows, int range, int bin) {
    if (range < 0 || bin < 0) {
        return 0;
    }
    const int row = range < rows ? range : rows - 1;
    const int column = bin < BINS ? bin : BINS - 1;
    return integral[row * BINS + column];
}

static inline uint32_t rectangle(const uint32_t *integral, int rows, int range, int bin,
                           int range_radius, int bin_radius) {
    const int last_range = range + range_radius;
    const int last_bin = bin + bin_radius;
    const int prior_range = range - range_radius - 1;
    const int prior_bin = bin - bin_radius - 1;
    return integral_at(integral, rows, last_range, last_bin) +
           integral_at(integral, rows, prior_range, prior_bin) -
           integral_at(integral, rows, last_range, prior_bin) -
           integral_at(integral, rows, prior_range, last_bin);
}

bool fp2_dss_fall_cfar(const int32_t *restrict magnitudes, uint32_t *restrict integral,
                        uint8_t *restrict mask, uint16_t range_count) {
    if (magnitudes == NULL || integral == NULL || mask == NULL ||
        range_count == 0 || range_count > FP2_DSS_FALL_INPUT_HEIGHT) {
        return false;
    }
    const uint32_t *previous = NULL;
    uint32_t *row = integral;
    const int32_t *magnitude = magnitudes;
    for (uint16_t range = 0; range < range_count; ++range) {
        uint32_t sum = 0;
        for (int bin = 0; bin < BINS; ++bin) {
            sum += (uint32_t)magnitude[bin];
            row[bin] = sum + (previous == NULL ? 0 : previous[bin]);
        }
        previous = row;
        row += BINS;
        magnitude += BINS;
    }

    // pow(5e-5, -1.0 / 464.0) - 1.0 in double precision.
    const double scale = 0x1.61744395e8c40p-6;
    for (int range = 0; range < range_count; ++range) {
        for (int bin = 0; bin < BINS; ++bin) {
            const uint32_t noise = rectangle(integral, range_count, range, bin, 14, 10) -
                                   rectangle(integral, range_count, range, bin, 6, 4);
            const int32_t threshold = (int32_t)((double)(float)signed_word(noise) * scale);
            const int cell = range * BINS + bin;
            mask[cell] = magnitudes[cell] > threshold ? UINT8_MAX : 0;
        }
    }
    return true;
}
