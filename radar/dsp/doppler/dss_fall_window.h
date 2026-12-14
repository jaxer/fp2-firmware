#ifndef FP2_DSS_FALL_WINDOW_H
#define FP2_DSS_FALL_WINDOW_H

#include <stdbool.h>

#include "dss_fall_twiddle.h"

// Write sample_count / 2 symmetric Q15 Hann coefficients in signed 32-bit
// storage, ordered from the first sample toward the center. The sample count
// must be a positive multiple of four. Mode 8 uses 64 samples.
size_t fp2_dss_fall_window_coefficients(uint16_t sample_count, int32_t *half_window,
                                        size_t capacity);

// Widen and multiply each interleaved imaginary/real pair in input order.
// Input has two lanes per sample, output has one pair per sample. Half_window has
// sample_count / 2 coefficients. Keep all three buffers disjoint.
bool fp2_dss_fall_window_apply(const int16_t *input, const int32_t *half_window,
                               uint16_t sample_count, Fp2DssFallQ31 *output);

#endif
