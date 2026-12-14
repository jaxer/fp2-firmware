#include "dss_fall_fft.h"

_Static_assert(sizeof(Fp2DssFallQ31) == 8, "complex Q31 sample must be 8 bytes");

static inline int32_t signed_word(uint32_t bits) {
#if defined(__TI_COMPILER_VERSION__)
    return (int32_t)bits;
#else
    const int32_t low = (int32_t)(bits & INT32_MAX);
    return low + ((bits >> 31) ? INT32_MIN : 0);
#endif
}

static inline Fp2DssFallQ31 add(Fp2DssFallQ31 left, Fp2DssFallQ31 right) {
    return (Fp2DssFallQ31){
        signed_word((uint32_t)left.imaginary + (uint32_t)right.imaginary),
        signed_word((uint32_t)left.real + (uint32_t)right.real),
    };
}

static inline Fp2DssFallQ31 subtract(Fp2DssFallQ31 left, Fp2DssFallQ31 right) {
    return (Fp2DssFallQ31){
        signed_word((uint32_t)left.imaginary - (uint32_t)right.imaginary),
        signed_word((uint32_t)left.real - (uint32_t)right.real),
    };
}

static inline int32_t multiply_q31(int32_t value, int32_t coefficient) {
#if defined(__TI_COMPILER_VERSION__)
    return _smpy32(value, coefficient);
#else
    // SMPY32 keeps the high product bits and saturates its sole overflow.
    const int64_t product = (int64_t)value * coefficient;
    if (product == (INT64_C(1) << 62)) {
        return INT32_MAX;
    }
    return signed_word((uint32_t)((uint64_t)product >> 31));
#endif
}

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(fp2_dss_fall_q31_rotate)
#pragma FUNC_ALWAYS_INLINE(add)
#pragma FUNC_ALWAYS_INLINE(subtract)
#pragma FUNC_ALWAYS_INLINE(radix_four)
#endif
Fp2DssFallQ31 fp2_dss_fall_q31_rotate(Fp2DssFallQ31 bin, Fp2DssFallQ31 weight) {
    const int32_t imag_cos = multiply_q31(bin.imaginary, weight.real);
    const int32_t real_sin = multiply_q31(bin.real, weight.imaginary);
    const int32_t real_cos = multiply_q31(bin.real, weight.real);
    const int32_t imag_sin = multiply_q31(bin.imaginary, weight.imaginary);
    return (Fp2DssFallQ31){
        signed_word((uint32_t)imag_cos + (uint32_t)real_sin),
        signed_word((uint32_t)real_cos - (uint32_t)imag_sin),
    };
}

static inline void radix_four(const Fp2DssFallQ31 *samples, size_t quarter, Fp2DssFallQ31 bins[4]) {
    const Fp2DssFallQ31 even_sum = add(samples[0], samples[2 * quarter]);
    const Fp2DssFallQ31 odd_sum = add(samples[quarter], samples[3 * quarter]);
    const Fp2DssFallQ31 even_difference = subtract(samples[0], samples[2 * quarter]);
    const Fp2DssFallQ31 odd_difference = subtract(samples[quarter], samples[3 * quarter]);
    const Fp2DssFallQ31 perpendicular = {
        odd_difference.real,
        signed_word(0u - (uint32_t)odd_difference.imaginary),
    };
    bins[0] = add(even_sum, odd_sum);
    bins[1] = add(even_difference, perpendicular);
    bins[2] = subtract(even_sum, odd_sum);
    bins[3] = subtract(even_difference, perpendicular);
}

// Disjoint quarter spans expose independent butterflies to the scheduler.
static void weighted_stage(Fp2DssFallQ31 *restrict s0, Fp2DssFallQ31 *restrict s1,
                             Fp2DssFallQ31 *restrict s2, Fp2DssFallQ31 *restrict s3,
                             const Fp2DssFallQ31 *restrict weights, size_t quarter) {
    for (size_t j = 0; j < quarter; ++j) {
        const Fp2DssFallQ31 a = s0[j], b = s1[j], c = s2[j], d = s3[j];
        const Fp2DssFallQ31 es = add(a, c), os = add(b, d);
        const Fp2DssFallQ31 ed = subtract(a, c), od = subtract(b, d);
        const Fp2DssFallQ31 perpendicular = {od.real, signed_word(0u - (uint32_t)od.imaginary)};
        s0[j] = add(es, os);
        s1[j] = fp2_dss_fall_q31_rotate(add(ed, perpendicular), weights[3 * j]);
        s2[j] = fp2_dss_fall_q31_rotate(subtract(es, os), weights[3 * j + 1]);
        s3[j] = fp2_dss_fall_q31_rotate(subtract(ed, perpendicular), weights[3 * j + 2]);
    }
}

bool fp2_dss_fall_fft(Fp2DssFallQ31 *restrict output, Fp2DssFallQ31 *restrict work,
                     const Fp2DssFallQ31 *restrict twiddles, uint16_t count) {
    if (output == NULL || work == NULL || twiddles == NULL ||
        count < 8 || count > 1024 || (count & (count - 1)) != 0) {
        return false;
    }

    size_t span = count;
    for (; span > 4; span >>= 2) {
        const size_t quarter = span >> 2;
        for (size_t base = 0; base < count; base += span) {
            Fp2DssFallQ31 *s0 = work + base;
            weighted_stage(s0, s0 + quarter, s0 + 2 * quarter, s0 + 3 * quarter, twiddles, quarter);
        }
        twiddles += 3 * quarter;
    }

    // The final butterflies scatter to natural frequency order.
    const size_t groups = span == 4 ? count >> 2 : count >> 1;
#if defined(__TI_COMPILER_VERSION__)
    unsigned digit_bits = 0;
    for (size_t n = groups; n > 1; n >>= 2) { digit_bits += 2; }
#endif
    for (size_t group = 0; group < groups; ++group) {
        size_t index = 0;
#if defined(__TI_COMPILER_VERSION__)
        const unsigned reversed = _bitr((unsigned)group) >> (32 - digit_bits);
        index = ((reversed & 0xaaaaaaaau) >> 1) | ((reversed & 0x55555555u) << 1);
#else
        size_t digits = group;
        for (size_t remaining = groups; remaining > 1; remaining >>= 2, digits >>= 2) {
            index = (index << 2) | (digits & 3);
        }
#endif

        const Fp2DssFallQ31 *samples = work + span * group;
        if (span == 4) {
            Fp2DssFallQ31 bins[4];
            radix_four(samples, 1, bins);
            for (size_t bin = 0; bin < 4; ++bin) {
                output[index + bin * groups] = bins[bin];
            }
        } else {
            output[index] = add(samples[0], samples[1]);
            output[index + groups] = subtract(samples[0], samples[1]);
        }
    }
    return true;
}
