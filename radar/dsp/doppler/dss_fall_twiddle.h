#ifndef FP2_DSS_FALL_TWIDDLE_H
#define FP2_DSS_FALL_TWIDDLE_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
    int32_t imaginary;
    int32_t real;
} Fp2DssFallQ31;

// Generate the Q31 FFT table for a power-of-two size from 8 through 1024.
// Each stage stores sin/cos pairs for the three radix-four branches in
// butterfly order. Returns the number of pairs written, or zero without
// writing if the size or buffer cannot hold a valid table.
size_t fp2_dss_fall_twiddles(uint16_t fft_size, Fp2DssFallQ31 *twiddles, size_t capacity);

#endif
