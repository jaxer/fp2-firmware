#include "dss_fall_twiddle.h"

#include "dss_math.h"

static int32_t quantize_q31(double value) {
    const double rounded = value * 2147483647.5 + 0.5;
    return rounded >= INT32_MAX ? INT32_MAX : (int32_t)rounded;
}

static Fp2DssFallQ31 twiddle_q31(unsigned index) {
    const double angle = (double)(index & 255) * 0x1.921fb54442d18p-8;
    const int32_t sine = quantize_q31(fp2_dss_twiddle_sine(angle));
    const int32_t cosine = quantize_q31(fp2_dss_twiddle_sine(angle + 0x1.921fb54442d18p+0));
    if (index < 256) {
        return (Fp2DssFallQ31){sine, cosine};
    }
    if (index < 512) {
        return (Fp2DssFallQ31){cosine, -sine};
    }
    return (Fp2DssFallQ31){-sine, -cosine};
}

size_t fp2_dss_fall_twiddles(uint16_t fft_size, Fp2DssFallQ31 *twiddles, size_t capacity) {
    if (!twiddles || fft_size < 8 || fft_size > 1024 || (fft_size & (fft_size - 1)) != 0) {
        return 0;
    }
    unsigned radix = fft_size;
    unsigned step = 1;
    while (radix > 4) {
        radix >>= 2;
    }
    for (unsigned span = fft_size; span < 1024; span <<= 1) {
        step <<= 1;
    }
    const size_t count = fft_size - radix;
    if (capacity < count) {
        return 0;
    }
    for (unsigned span = fft_size; span > 4; span >>= 2, step <<= 2) {
        for (unsigned offset = 0; offset < span / 4; ++offset) {
            const unsigned angle = offset * step;
            *twiddles++ = twiddle_q31(angle);
            *twiddles++ = twiddle_q31(2 * angle);
            *twiddles++ = twiddle_q31(3 * angle);
        }
    }
    return count;
}
