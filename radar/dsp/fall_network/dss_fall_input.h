#ifndef FP2_DSS_FALL_INPUT_H
#define FP2_DSS_FALL_INPUT_H

#include "dss_fall_twiddle.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Subtract each lane's mean over the immediately preceding history_count
// chirps. The count must be a nonzero power of two. Input contains the history
// prefix followed by chirp_count samples. Provide two consecutive halfwords
// per chirp in both arrays. The arrays must be disjoint.
bool fp2_dss_fall_condition_chirps(const int16_t *samples, uint16_t history_count,
                                    uint16_t chirp_count, int16_t *conditioned);

// Add one antenna's interleaved signed 32-bit FFT components to a power row.
// Accumulate the antennas in acquisition order into a cleared row.
void fp2_dss_fall_add_power(float *power, const Fp2DssFallQ31 *fft, size_t count);

// Convert a completed finite, nonnegative power row to classifier magnitudes.
// The output can reuse the power row in place.
void fp2_dss_fall_magnitude_row(float *output, const float *power, size_t count);

#endif
