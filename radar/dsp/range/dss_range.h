#ifndef FP2_RADAR_DSS_RANGE_H
#define FP2_RADAR_DSS_RANGE_H

#include "dss_doppler.h"

// Generate sample_count / 2 Q15 Hann coefficients, from the first sample
// toward the center of the chirp. The ADC sample count must be even and
// at least two. Return the number written or zero when the input is invalid.
size_t fp2_dss_range_window_coefficients(uint16_t sample_count, int16_t *half_window,
                                         size_t capacity);

// Apply the half-window symmetrically in place, then clear the rest of the
// range FFT buffer. chirp has fft_size entries and half_window has
// sample_count / 2 entries. Keep the two buffers disjoint.
bool fp2_dss_window_range_chirp(Fp2DssIq16 *chirp, uint16_t sample_count,
                                uint16_t fft_size, const int16_t *half_window);

// Build the native Q15 coefficient table for powers of two from 16 to 1024.
// The table holds fft_size minus the terminal radix, two or four, entries.
// Returns the number written or zero on failure.
size_t fp2_dss_range_twiddles(uint16_t fft_size, Fp2DssIq16 *twiddles, size_t capacity);

// Transform the windowed chirp to packed IQ16 range bins in natural order.
// The transform overwrites chirp and requires disjoint chirp, coefficient
// and output buffers. fft_size must be a power of two from 16 to 1024.
bool fp2_dss_range_fft(Fp2DssIq16 *chirp, uint16_t fft_size,
                       const Fp2DssIq16 *twiddles, Fp2DssIq16 *bins);

#endif
