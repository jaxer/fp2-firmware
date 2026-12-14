#ifndef FP2_DSS_MATH_H
#define FP2_DSS_MATH_H

#include <stdint.h>

#ifndef __TMS320C6X__
#include <math.h>
#endif

static inline float fp2_dss_absolute(float value) {
    union {
        float value;
        uint32_t bits;
    } word = {.value = value};
    word.bits &= UINT32_C(0x7fffffff);
    return word.value;
}

static inline int fp2_dss_nearest_integer(float value) {
#ifdef __TMS320C6X__
#ifdef __TI_COMPILER_VERSION__
    return _spint(value);
#else
    int rounded;
    __asm__("spint .L1 %1,%0\n\tnop 3" : "=a"(rounded) : "a"(value));
    return rounded;
#endif
#else
    const int whole = (int)value;
    const float fraction = value - (float)whole;
    if (fp2_dss_absolute(fraction) > 0.5f ||
        (fp2_dss_absolute(fraction) == 0.5f && whole % 2 != 0)) {
        return whole + (fraction > 0.0f ? 1 : -1);
    }
    return whole;
#endif
}

static inline float fp2_dss_reduced_sine(float reduced) {
    const float square = reduced * reduced;
    float correction = -0x1.9f6444p-13f + square * 0x1.5d38b6p-19f;
    correction = 0x1.110e7cp-7f + square * correction;
    correction = -0x1.555548p-3f + square * correction;
    return reduced + reduced * (square * correction);
}

static inline double fp2_dss_twiddle_sine(double angle) {
    const double half_turns = angle * 0x1.45f306dc9c883p-2;
    unsigned nearest = (unsigned)half_turns;
    const double fraction = half_turns - (double)nearest;
    if (fraction > 0.5 || (fraction == 0.5 && (nearest & 1))) {
        ++nearest;
    }

    // The setup routine reduces by the high and low parts of pi separately.
    const double reduced = (angle - (double)nearest * 0x1.9220000000000p+1) -
                           (double)nearest * -0x1.2aeef4b9ee59ep-17;
    const double square = reduced * reduced;
    const double fourth = square * square;
    const double odd = -0x1.5555555555555p-3 + fourth *
        (-0x1.a01a01a013e1ap-13 + fourth *
            (-0x1.ae6454b5dc0abp-26 - fourth * 0x1.ae420dc08499cp-41));
    const double even = 0x1.11111111110b0p-7 + fourth *
        (0x1.71de3a524f063p-19 + fourth *
            (0x1.6123c686ad430p-33 + fourth * 0x1.880ff6993df95p-49));
    const double value = reduced + reduced * (square * odd + fourth * even);
    return (nearest & 1) ? -value : value;
}

#ifndef __TMS320C6X__
#ifdef FP2_DSS_TABLE_SEEDS
// Host model of the C674x reciprocal instructions: the top eight fraction
// bits address a table of rounded seeds. Needed to replay device recordings.
static inline float table_seed(float value, int root) {
    union { float value; uint32_t bits; } input = {.value = value};
    input.bits &= UINT32_C(0xffff8000);
    const double x = input.value;
    union { double value; uint64_t bits; } seed = {.value = root ? 1.0 / sqrt(x) : 1.0 / x};
    if (isfinite(seed.value)) seed.bits += UINT64_C(1) << 43;
    seed.bits &= UINT64_C(0xfffff00000000000);
    return (float)seed.value;
}
#else
static inline float reciprocal_seed(double estimate) {
    // Default host approximation: the estimate truncated to an eight-bit mantissa.
    union {
        double value;
        uint64_t bits;
    } state = {.value = estimate};
    state.bits &= UINT64_C(0xfffff00000000000);
    return (float)state.value;
}
#endif
#endif

static inline float reciprocal_estimate(float value) {
#ifdef __TMS320C6X__
#ifdef __TI_COMPILER_VERSION__
    return _rcpsp(value);
#else
    float estimate;
    __asm__("rcpsp .S1 %1,%0" : "=a"(estimate) : "a"(value));
    return estimate;
#endif
#elif defined(FP2_DSS_TABLE_SEEDS)
    return table_seed(value, 0);
#else
    return reciprocal_seed(1.0 / (double)value);
#endif
}

static inline float refined_reciprocal(float value) {
    float estimate = reciprocal_estimate(value);
    estimate *= 2.0f - estimate * value;
    return estimate * (2.0f - estimate * value);
}

// The L1P Hann generator's trigonometric kernel groups terms by angle^4.
static inline float fp2_dss_window_sine(float angle) {
    const int half_turns = fp2_dss_nearest_integer(angle * 0x1.45f306p-2f);
    const float turns = (float)half_turns;
    const float reduced = (angle - turns * 0x1.920000p+1f) - turns * 0x1.fb5444p-11f;
    float sine = reduced;
    if (fp2_dss_absolute(reduced) >= 0x1p-12f) {
        const float square = reduced * reduced;
        const float fourth = square * square;
        const float low = (-0x1.555548p-3f + fourth * -0x1.9f6444p-13f) * square;
        const float high = (0x1.110e7cp-7f + fourth * 0x1.5d38b6p-19f) * fourth;
        sine = reduced + reduced * (high + low);
    }
    return half_turns % 2 != 0 ? -sine : sine;
}

// Both coefficient widths use the same Q15 scale and recurrence. Call with
// exactly one output, holding sample_count / 2 coefficients.
static inline void fp2_dss_hann_coefficients(uint16_t sample_count, int16_t *narrow,
                                              int32_t *wide) {
    const float denominator = (float)(sample_count - 1);
    double reciprocal = reciprocal_estimate(denominator);
    for (unsigned i = 0; i < 3; ++i) {
        reciprocal *= 2.0 - (double)denominator * reciprocal;
    }
    const float step = (float)(0x1.921fb54442d18p+2 * reciprocal);
    const float sine_step = fp2_dss_window_sine(step);
    const float cosine_step = fp2_dss_window_sine(step + 0x1.921fb6p+0f);
    float sine = 0.0f;
    float cosine = 1.0f;
    for (unsigned i = 0; i < sample_count / 2u; ++i) {
        const int32_t rounded = (int32_t)((double)(1.0f - cosine) * 16384.0 + 0.5);
        const int32_t coefficient = rounded > INT16_MAX ? INT16_MAX : rounded;
        if (wide) {
            wide[i] = coefficient;
        } else {
            narrow[i] = (int16_t)coefficient;
        }
        const float next_sine = sine_step * cosine + cosine_step * sine;
        cosine = cosine_step * cosine - sine_step * sine;
        sine = next_sine;
    }
}

static inline float inverse_sqrt_estimate(float value) {
#ifdef __TMS320C6X__
#ifdef __TI_COMPILER_VERSION__
    return _rsqrsp(value);
#else
    float estimate;
    __asm__("rsqrsp .S1 %1,%0" : "=a"(estimate) : "a"(value));
    return estimate;
#endif
#elif defined(FP2_DSS_TABLE_SEEDS)
    return table_seed(value, 1);
#else
    // The instruction replay seeds negative pivots with positive quiet NaN.
    // libm's sqrt domain error can instead produce a negative NaN.
    if (value < 0.0f) return NAN;
    return reciprocal_seed(1.0 / sqrt((double)value));
#endif
}

static inline float refined_inverse_sqrt(float value) {
    float estimate = inverse_sqrt_estimate(value);
    const float half = 0.5f * value;
    estimate *= 1.5f - estimate * (estimate * half);
    return estimate * (1.5f - estimate * (estimate * half));
}

#endif
