#ifndef FP2_DSS_FALL_FFT_H
#define FP2_DSS_FALL_FFT_H

#include "dss_fall_twiddle.h"

// Conjugate complex multiply with the DSP's saturating Q31 products.
Fp2DssFallQ31 fp2_dss_fall_q31_rotate(Fp2DssFallQ31 sample, Fp2DssFallQ31 weight);

#include <stdbool.h>

// Transform 8 to 1024 complex samples at a power-of-two length. The
// caller supplies separate output and work buffers of count pairs and
// a table from fp2_dss_fall_twiddles. The transform overwrites work.
bool fp2_dss_fall_fft(Fp2DssFallQ31 *output, Fp2DssFallQ31 *work,
                     const Fp2DssFallQ31 *twiddles, uint16_t count);

#endif
