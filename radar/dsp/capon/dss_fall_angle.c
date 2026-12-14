#include "dss_fall_angle.h"
#include "dss_math.h"

_Static_assert(sizeof(Fp2DssFallSteering) == 4, "packed angle steering pair must be 4 bytes");

static inline int32_t signed_word(uint32_t bits) {
#if defined(__TI_COMPILER_VERSION__)
    return (int32_t)bits;
#else
    const int32_t low = (int32_t)(bits & INT32_MAX);
    return low + ((bits >> 31) ? INT32_MIN : 0);
#endif
}

#if !defined(__TI_COMPILER_VERSION__)
static inline uint32_t rounded_product(int16_t coefficient, int32_t value) {
    // MPY2IR adds half a Q15 unit before shifting and saturates its sole overflow.
    const int64_t product = (int64_t)coefficient * value + 16384;
    if (product >= (INT64_C(1) << 46)) {
        return INT32_MAX;
    }
    return (uint32_t)((uint64_t)product >> 15);
}

#endif

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(fp2_dss_fall_angle_rotate)
#endif
Fp2DssFallQ31 fp2_dss_fall_angle_rotate(Fp2DssFallQ31 sample, Fp2DssFallSteering weight) {
#if defined(__TI_COMPILER_VERSION__)
    const unsigned packed = (uint16_t)weight.cosine | ((unsigned)(uint16_t)weight.sine << 16);
    const long long i = _mpy2ir(packed, sample.imaginary);
    const long long r = _mpy2ir(packed, sample.real);
    return (Fp2DssFallQ31){
        (int32_t)((unsigned)_loll(i) - (unsigned)_hill(r)),
        (int32_t)((unsigned)_hill(i) + (unsigned)_loll(r)),
    };
#else
    const uint32_t low = rounded_product(weight.cosine, sample.imaginary) -
                         rounded_product(weight.sine, sample.real);
    const uint32_t high = rounded_product(weight.sine, sample.imaginary) +
                          rounded_product(weight.cosine, sample.real);
    return (Fp2DssFallQ31){signed_word(low), signed_word(high)};
#endif
}

void fp2_dss_fall_angle_accumulate(Fp2DssFallQ31 spectrum[restrict FP2_DSS_FALL_ANGLE_BINS],
                                   const Fp2DssFallSteering steering[restrict FP2_DSS_FALL_ANGLE_BINS],
                                   const Fp2DssFallQ31 *restrict sample) {
    for (size_t bin = 0; bin < FP2_DSS_FALL_ANGLE_BINS; ++bin) {
        const Fp2DssFallQ31 rotated = fp2_dss_fall_angle_rotate(*sample, steering[bin]);
        spectrum[bin].imaginary = signed_word((uint32_t)spectrum[bin].imaginary + (uint32_t)rotated.imaginary);
        spectrum[bin].real = signed_word((uint32_t)spectrum[bin].real + (uint32_t)rotated.real);
    }
}

// Four antennas per pass keep the coefficient loads and both multiplier
// units busy, with one spectrum load/store per angle. Every rounded product
// is retained; only exact modulo-2^32 integer additions are combined.
static void angle_group_four(Fp2DssFallQ31 *restrict spectrum,
                               const Fp2DssFallSteering *restrict w0,
                               const Fp2DssFallSteering *restrict w1,
                               const Fp2DssFallSteering *restrict w2,
                               const Fp2DssFallSteering *restrict w3,
                               const Fp2DssFallQ31 *restrict samples) {
#if defined(__TI_COMPILER_VERSION__)
    _nassert(((uintptr_t)spectrum & 7u) == 0);
    _nassert(((uintptr_t)w0 & 3u) == 0);
    _nassert(((uintptr_t)w1 & 3u) == 0);
    _nassert(((uintptr_t)w2 & 3u) == 0);
    _nassert(((uintptr_t)w3 & 3u) == 0);
#endif
    const Fp2DssFallQ31 a = samples[0], b = samples[1], c = samples[2], d = samples[3];
#if defined(__TI_COMPILER_VERSION__)
#pragma MUST_ITERATE(172, 172, 172)
#pragma UNROLL(1)
#endif
    for (unsigned bin = 0; bin < FP2_DSS_FALL_ANGLE_BINS; ++bin) {
        uint32_t imaginary, real;
#if defined(__TI_COMPILER_VERSION__)
        const long long prior = _amem8_const(spectrum + bin);
        imaginary = _loll(prior);
        real = _hill(prior);
#define ADD_ROTATED(value, table) do { \
        const unsigned weight = _amem4_const((table) + bin); \
        const long long qi = _mpy2ir(weight, (value).imaginary); \
        const long long qr = _mpy2ir(weight, (value).real); \
        imaginary += (unsigned)_loll(qi) - (unsigned)_hill(qr); \
        real += (unsigned)_hill(qi) + (unsigned)_loll(qr); \
    } while (0)
#else
        imaginary = (uint32_t)spectrum[bin].imaginary;
        real = (uint32_t)spectrum[bin].real;
#define ADD_ROTATED(value, table) do { \
        const Fp2DssFallQ31 rotated = fp2_dss_fall_angle_rotate(value, (table)[bin]); \
        imaginary += (uint32_t)rotated.imaginary; \
        real += (uint32_t)rotated.real; \
    } while (0)
#endif
        ADD_ROTATED(a, w0);
        ADD_ROTATED(b, w1);
        ADD_ROTATED(c, w2);
        ADD_ROTATED(d, w3);
#undef ADD_ROTATED
#if defined(__TI_COMPILER_VERSION__)
        _amem8(spectrum + bin) = _itoll(real, imaginary);
#else
        spectrum[bin] = (Fp2DssFallQ31){signed_word(imaginary), signed_word(real)};
#endif
    }
}

void fp2_dss_fall_angle_spectrum(Fp2DssFallQ31 *restrict spectrum,
                                  const Fp2DssFallSteering weights[restrict FP2_RADAR_ANTENNAS][FP2_DSS_FALL_ANGLE_BINS],
                                  const Fp2DssFallQ31 samples[restrict FP2_RADAR_ANTENNAS]) {
    for (unsigned bin = 0; bin < FP2_DSS_FALL_ANGLE_BINS; ++bin) { spectrum[bin] = (Fp2DssFallQ31){0}; }
#if defined(__TI_COMPILER_VERSION__)
    if ((((uintptr_t)spectrum & 7u) | ((uintptr_t)weights & 3u)) != 0) {
        for (unsigned antenna = 0; antenna < FP2_RADAR_ANTENNAS; ++antenna) {
            fp2_dss_fall_angle_accumulate(spectrum, weights[antenna], samples + antenna);
        }
        return;
    }
#endif
    for (unsigned antenna = 0; antenna < FP2_RADAR_ANTENNAS; antenna += 4) {
        angle_group_four(spectrum, weights[antenna], weights[antenna + 1],
                         weights[antenna + 2], weights[antenna + 3], samples + antenna);
    }
}

uint16_t fp2_dss_fall_angle_peak(const Fp2DssFallQ31 spectrum[restrict FP2_DSS_FALL_ANGLE_BINS],
                                  float power[restrict FP2_DSS_FALL_ANGLE_BINS], float *restrict maximum) {
    float even_best = 0.0f, odd_best = 0.0f;
    uint16_t even_peak = 0, odd_peak = 0;
    for (uint16_t bin = 0; bin < FP2_DSS_FALL_ANGLE_BINS; bin += 2) {
        const float ei = (float)spectrum[bin].imaginary, er = (float)spectrum[bin].real;
        const float oi = (float)spectrum[bin + 1].imaginary, odd_real = (float)spectrum[bin + 1].real;
        const float even = ei * ei + er * er;
        const float odd = oi * oi + odd_real * odd_real;
        power[bin] = even;
        power[bin + 1] = odd;
        if (even > even_best) { even_best = even; even_peak = bin; }
        if (odd > odd_best) { odd_best = odd; odd_peak = bin + 1; }
    }
    const bool choose_even = even_best > odd_best;
    *maximum = choose_even ? even_best : odd_best;
    return choose_even ? even_peak : odd_peak;
}

static float arcsine_polynomial(float x) {
    const float square = x * x;
    const float fourth = square * square;
    const float sixth = fourth * square;
    const float eighth = fourth * fourth;
    const float tenth = fourth * sixth;
    const float twelfth = fourth * eighth;
    const float high = (tenth * 0x1.769578p-6f) +
                       twelfth * (0x1.527be8p-6f +
                                  (square * -0x1.67d028p-7f + fourth * 0x1.b232dep-5f));
    const float low = (square * 0x1.555456p-3f + fourth * 0x1.33578cp-4f) +
                      (sixth * 0x1.6c246cp-5f + eighth * 0x1.f5f0eep-6f);
    return x + x * (high + low);
}

bool fp2_dss_fall_angle_project(float azimuth_ratio, uint16_t elevation_bin,
                                float *azimuth, float *elevation) {
    const float magnitude = fp2_dss_absolute(azimuth_ratio);
    if (magnitude > 1.0f) {
        return false;
    }

    float angle;
    if (magnitude > 0x1.6a09e6p-1f) {
        const float square = 1.0f - magnitude * magnitude;
        float complement = 0.0f;
        if (square > 0.0f) {
            const float half = 0.5f * square;
            float reciprocal = inverse_sqrt_estimate(square);
            reciprocal *= 1.5f - half * (reciprocal * reciprocal);
            reciprocal *= 1.5f - half * (reciprocal * reciprocal);
            complement = square * reciprocal;
        }
        angle = 0x1.921fb6p+0f - arcsine_polynomial(complement);
    } else {
        angle = arcsine_polynomial(magnitude);
    }
    *azimuth = azimuth_ratio < 0.0f ? -angle : angle;
    *elevation = (float)(((double)elevation_bin - 86.0) * 0x1.1df46a2529d39p-6);
    return true;
}

float fp2_dss_fall_angle_score(float power) {
#ifdef __TMS320C6X__
    if (power == 0.0f) {
        return 0.0f;
    }
    const double value = power;
    double reciprocal;
#if defined(__TI_COMPILER_VERSION__)
    reciprocal = _rsqrdp(value);
#else
    __asm__("rsqrdp .S1 %P1:%p1,%P0:%p0\n\tnop 1" : "=a"(reciprocal) : "a"(value));
#endif
    for (unsigned i = 0; i < 3; ++i) {
        reciprocal += reciprocal * (0.5 - ((value * reciprocal) * 0.5) * reciprocal);
    }
    const double root = value * reciprocal;
    return (float)(root + root * (0.5 - ((0.5 * root) * reciprocal)));
#else
    return (float)sqrt((double)power);
#endif
}
