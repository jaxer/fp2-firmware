#include "dss_fall_window.h"
#include "dss_math.h"

size_t fp2_dss_fall_window_coefficients(uint16_t sample_count, int32_t *half_window,
                                        size_t capacity) {
    const size_t count = sample_count / 2;
    if (!count || sample_count % 4 || capacity < count || !half_window) {
        return 0;
    }
    fp2_dss_hann_coefficients(sample_count, NULL, half_window);
    return count;
}

#if !defined(__TMS320C6X__) && !defined(__TI_COMPILER_VERSION__)
static int32_t apply_weight(int16_t lane, int32_t coefficient) {
    const int64_t rounded = ((int64_t)lane * coefficient + INT64_C(0x4000)) >> 15;
    return rounded > INT32_MAX ? INT32_MAX : (int32_t)rounded;
}
#endif

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(apply_pair)
#endif
static inline Fp2DssFallQ31 apply_pair(const int16_t *sample, int32_t coefficient) {
#if defined(__TMS320C6X__) || defined(__TI_COMPILER_VERSION__)
    const uint32_t packed = (uint16_t)sample[0] | (uint32_t)(uint16_t)sample[1] << 16;
#if defined(__TI_COMPILER_VERSION__)
    const uint64_t result = _mpy2ir(packed, coefficient);
#else
    uint64_t result;
    // The compiler cannot schedule the instruction's three delay slots.
    __asm__("mpy2ir .M1 %1,%2,%0\n\tnop 3"
            : "=a"(result) : "a"(packed), "a"(coefficient));
#endif
    return (Fp2DssFallQ31){(int32_t)result, (int32_t)(result >> 32)};
#else
    return (Fp2DssFallQ31){
        .imaginary = apply_weight(sample[0], coefficient),
        .real = apply_weight(sample[1], coefficient),
    };
#endif
}

bool fp2_dss_fall_window_apply(const int16_t *restrict input, const int32_t *restrict half_window,
                               uint16_t sample_count, Fp2DssFallQ31 *restrict output) {
    if (!sample_count || sample_count % 4 || !input || !half_window || !output) {
        return false;
    }
    const size_t half = sample_count / 2u;
    Fp2DssFallQ31 *restrict rising = output;
    Fp2DssFallQ31 *restrict falling = output + half;
    for (size_t i = 0; i < half; ++i) {
        const size_t last = half - 1 - i;
        const int32_t coefficient = half_window[i];
        rising[i] = apply_pair(input + 2 * i, coefficient);
        falling[last] = apply_pair(input + 2 * (last + half), coefficient);
    }
    return true;
}
