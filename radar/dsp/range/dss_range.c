#include "dss_range.h"
#include "dss_math.h"

size_t fp2_dss_range_window_coefficients(uint16_t sample_count, int16_t *half_window,
                                         size_t capacity) {
    const size_t count = sample_count / 2;
    if (!count || sample_count % 2 || capacity < count) {
        return 0;
    }
    fp2_dss_hann_coefficients(sample_count, half_window, NULL);
    return count;
}

static inline int16_t apply_q15_weight(int16_t sample, int16_t weight) {
    const int32_t rounded = ((int32_t)sample * weight + INT32_C(0x4000)) >> 15;
    return rounded > INT16_MAX ? INT16_MAX : (int16_t)rounded;
}

bool fp2_dss_window_range_chirp(Fp2DssIq16 *restrict chirp, uint16_t sample_count,
                                uint16_t fft_size, const int16_t *restrict half_window) {
    if (sample_count < 2 || sample_count % 2 || sample_count > fft_size) {
        return false;
    }
    // The two halves never overlap. Separate pointers let the compiler pipeline the loop.
    Fp2DssIq16 *restrict rising = chirp;
    Fp2DssIq16 *restrict falling = chirp + sample_count / 2;
    const unsigned half = sample_count / 2;
    for (unsigned i = 0; i < half; ++i) {
        const unsigned mirror = half - 1 - i;
        const int16_t weight = half_window[i];
        rising[i].imaginary = apply_q15_weight(rising[i].imaginary, weight);
        rising[i].real = apply_q15_weight(rising[i].real, weight);
        falling[mirror].imaginary = apply_q15_weight(falling[mirror].imaginary, weight);
        falling[mirror].real = apply_q15_weight(falling[mirror].real, weight);
    }
    for (unsigned i = sample_count; i < fft_size; ++i) {
        chirp[i] = (Fp2DssIq16){0};
    }
    return true;
}

static bool supported_range_fft(uint16_t fft_size) {
    return fft_size >= 16 && fft_size <= 1024 && (fft_size & (fft_size - 1)) == 0;
}

static int16_t range_twiddle_component(double value) {
    // Round through a first-quadrant Q31 value to Q15.
    const double scaled = value * 2147483647.5 + 0.5;
    const int32_t q31 = scaled >= INT32_MAX ? INT32_MAX : (int32_t)scaled;
    return q31 >= INT32_MAX - 32768 ? INT16_MAX : (int16_t)((q31 + 32768) >> 16);
}

static Fp2DssIq16 range_twiddle(unsigned index) {
    const double angle = (double)(index & 255) * 0x1.921fb54442d18p-8;
    const int16_t sine = range_twiddle_component(fp2_dss_twiddle_sine(angle));
    const int16_t cosine = range_twiddle_component(fp2_dss_twiddle_sine(angle + 0x1.921fb54442d18p+0));
    switch (index >> 8) {
    case 0:
        return (Fp2DssIq16){sine, cosine};
    case 1:
        return (Fp2DssIq16){cosine, -sine};
    default:
        return (Fp2DssIq16){-sine, -cosine};
    }
}

size_t fp2_dss_range_twiddles(uint16_t fft_size, Fp2DssIq16 *twiddles, size_t capacity) {
    if (!supported_range_fft(fft_size) || !twiddles) {
        return 0;
    }
    unsigned step = 1;
    for (unsigned span = fft_size; span < 1024; span <<= 1) {
        step <<= 1;
    }
    unsigned terminal_radix = fft_size;
    while (terminal_radix > 4) {
        terminal_radix >>= 2;
    }
    const size_t count = fft_size - terminal_radix;
    if (capacity < count) {
        return 0;
    }
    for (unsigned span = fft_size; span > 4; span >>= 2, step <<= 2) {
        for (unsigned j = 0; j < span / 4; j += 2) {
            // Each branch stores the coefficients for two adjacent butterflies.
            for (unsigned branch = 1; branch <= 3; ++branch) {
                for (unsigned lane = 0; lane < 2; ++lane) {
                    Fp2DssIq16 weight = range_twiddle((j + lane) * branch * step);
                    if (branch == 2) {
                        weight.imaginary = -weight.imaginary;
                        weight.real = -weight.real;
                    }
                    *twiddles++ = weight;
                }
            }
        }
    }
    return count;
}

static inline Fp2DssIq16 add_iq(Fp2DssIq16 a, Fp2DssIq16 b) {
    // The packed DSP butterfly instructions wrap each halfword separately.
    return (Fp2DssIq16){(int16_t)(a.imaginary + b.imaginary), (int16_t)(a.real + b.real)};
}

static inline Fp2DssIq16 subtract_iq(Fp2DssIq16 a, Fp2DssIq16 b) {
    return (Fp2DssIq16){(int16_t)(a.imaginary - b.imaginary), (int16_t)(a.real - b.real)};
}

static inline int32_t saturating_add(int32_t a, int32_t b) {
#if defined(__TI_COMPILER_VERSION__)
    return _sadd(a, b);
#elif defined(__TMS320C6X__)
    return __builtin_c6x_sadd(a, b);
#else
    const int64_t sum = (int64_t)a + b;
    if (sum > INT32_MAX) {
        return INT32_MAX;
    }
    return sum < INT32_MIN ? INT32_MIN : (int32_t)sum;
#endif
}

static inline int16_t rounded_q16(int32_t first, int32_t second) {
    // Two 16-bit products stay inside 32 bits except for a sum of 2^31. The
    // saturating adds turn that sum, and every sum that rounds to 2^15, into INT16_MAX.
    return (int16_t)(saturating_add(saturating_add(first, second), 32768) >> 16);
}

static inline Fp2DssIq16 multiply_and_scale(Fp2DssIq16 value, Fp2DssIq16 weight) {
    // Q16 rounding applies the Q15 coefficient and divides the stage by two.
    const int32_t real = value.real;
    const int32_t imag = value.imaginary;
    return (Fp2DssIq16){
        rounded_q16(real * weight.imaginary, imag * weight.real),
        rounded_q16(real * weight.real, -(imag * weight.imaginary)),
    };
}

// One radix-4 butterfly in place on element `index` of four quarter spans.
#define WEIGHTED_BUTTERFLY(index, w1, w2, w3) do { \
    const Fp2DssIq16 a = s0[index], b = s1[index], c = s2[index], d = s3[index]; \
    const Fp2DssIq16 even_sum = add_iq(a, c); \
    const Fp2DssIq16 odd_sum = add_iq(b, d); \
    const Fp2DssIq16 even_difference = subtract_iq(a, c); \
    const Fp2DssIq16 odd_difference = subtract_iq(b, d); \
    const Fp2DssIq16 rotated = {odd_difference.real, (int16_t)-odd_difference.imaginary}; \
    s0[index] = (Fp2DssIq16){ \
        (int16_t)((even_sum.imaginary + odd_sum.imaginary + 1) >> 1), \
        (int16_t)((even_sum.real + odd_sum.real + 1) >> 1), \
    }; \
    s1[index] = multiply_and_scale(add_iq(even_difference, rotated), w1); \
    s2[index] = multiply_and_scale(subtract_iq(odd_sum, even_sum), w2); \
    s3[index] = multiply_and_scale(subtract_iq(even_difference, rotated), w3); \
} while (0)

// The four quarter spans and the coefficients never overlap. Stating that in the
// parameters lets the compiler overlap successive butterflies.
static void weighted_stage(Fp2DssIq16 *restrict s0, Fp2DssIq16 *restrict s1,
                           Fp2DssIq16 *restrict s2, Fp2DssIq16 *restrict s3,
                           const Fp2DssIq16 *restrict weights, unsigned quarter) {
    // Each six-entry record holds the coefficients of two adjacent butterflies.
    for (unsigned j = 0; j < quarter; j += 2, weights += 6) {
        WEIGHTED_BUTTERFLY(j, weights[0], weights[2], weights[4]);
        WEIGHTED_BUTTERFLY(j + 1, weights[1], weights[3], weights[5]);
    }
}

// Reverse the base-4 digits of an index below 4^digits.
static inline unsigned reverse_quaternary(unsigned value, unsigned digits) {
#if defined(__TI_COMPILER_VERSION__)
    const unsigned bits = _bitr(value) >> (32 - 2 * digits);
    return ((bits & UINT32_C(0xaaaaaaaa)) >> 1) | ((bits & UINT32_C(0x55555555)) << 1);
#else
    unsigned reversed = 0;
    for (unsigned i = 0; i < digits; ++i) {
        reversed = (reversed << 2) | (value & 3);
        value >>= 2;
    }
    return reversed;
#endif
}

bool fp2_dss_range_fft(Fp2DssIq16 *restrict chirp, uint16_t fft_size,
                       const Fp2DssIq16 *restrict twiddles, Fp2DssIq16 *restrict bins) {
    if (!supported_range_fft(fft_size)) {
        return false;
    }
    unsigned span = fft_size;
    for (; span > 4; span >>= 2) {
        const unsigned quarter = span / 4;
        for (unsigned base = 0; base < fft_size; base += span) {
            Fp2DssIq16 *first = chirp + base;
            weighted_stage(first, first + quarter, first + 2 * quarter, first + 3 * quarter,
                           twiddles, quarter);
        }
        twiddles += 3 * quarter;
    }

    const unsigned groups = span == 4 ? fft_size / 4 : fft_size / 2;
    unsigned digits = 0;
    for (unsigned remaining = groups; remaining > 1; remaining >>= 2) {
        ++digits;
    }
    if (span == 4) {
        Fp2DssIq16 *restrict out0 = bins;
        Fp2DssIq16 *restrict out1 = out0 + groups;
        Fp2DssIq16 *restrict out2 = out1 + groups;
        Fp2DssIq16 *restrict out3 = out2 + groups;
        for (unsigned group = 0; group < groups; ++group) {
            const unsigned reversed = reverse_quaternary(group, digits);
            const Fp2DssIq16 a = chirp[4 * group], b = chirp[4 * group + 1];
            const Fp2DssIq16 c = chirp[4 * group + 2], d = chirp[4 * group + 3];
            const Fp2DssIq16 even_sum = add_iq(a, c);
            const Fp2DssIq16 odd_sum = add_iq(b, d);
            const Fp2DssIq16 even_difference = subtract_iq(a, c);
            const Fp2DssIq16 odd_difference = subtract_iq(b, d);
            const Fp2DssIq16 rotated = {odd_difference.real, (int16_t)-odd_difference.imaginary};
            out0[reversed] = add_iq(even_sum, odd_sum);
            out1[reversed] = add_iq(even_difference, rotated);
            out2[reversed] = subtract_iq(even_sum, odd_sum);
            out3[reversed] = subtract_iq(even_difference, rotated);
        }
    } else {
        for (unsigned group = 0; group < groups; ++group) {
            const unsigned reversed = reverse_quaternary(group, digits);
            const Fp2DssIq16 a = chirp[2 * group], b = chirp[2 * group + 1];
            bins[reversed] = add_iq(a, b);
            bins[reversed + groups] = subtract_iq(a, b);
        }
    }
    return true;
}
