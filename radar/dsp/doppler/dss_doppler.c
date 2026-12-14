#include "dss_doppler.h"
#include "dss_math.h"

#if defined(__TI_COMPILER_VERSION__)
#include <c6x.h>
#endif

_Static_assert(sizeof(Fp2DssIq16) == 4, "radar cube sample must be 4 bytes");
_Static_assert(sizeof(Fp2DssAntennaWeight) == 8, "complex weight must be 8 bytes");
_Static_assert(sizeof(Fp2DssComplex) == 8, "complex FFT sample must be 8 bytes");

static inline Fp2DssComplex weighted_sample(Fp2DssIq16 sample, Fp2DssAntennaWeight weight) {
    const float i = sample.imaginary;
    const float r = sample.real;
    return (Fp2DssComplex){
        .real = i * weight.imaginary + r * weight.real,
        .imaginary = i * weight.real - r * weight.imaginary,
    };
}

bool fp2_dss_beamform_chirps(const Fp2DssIq16 *restrict samples, const Fp2DssAntennaWeight *restrict weights,
                             uint8_t antenna_count, uint16_t chirp_count,
                             Fp2DssComplex *restrict chirps) {
    if (!antenna_count || !chirp_count || (chirp_count & 1)) {
        return false;
    }

    for (uint16_t chirp = 0; chirp < chirp_count; ++chirp) {
        chirps[chirp] = weighted_sample(samples[chirp], weights[0]);
    }
    for (uint8_t antenna = 1; antenna < antenna_count; ++antenna) {
        samples += chirp_count;
        const Fp2DssAntennaWeight weight = weights[antenna];
        for (uint16_t chirp = 0; chirp < chirp_count; ++chirp) {
            const Fp2DssComplex term = weighted_sample(samples[chirp], weight);
            chirps[chirp].real = term.real + chirps[chirp].real;
            chirps[chirp].imaginary = term.imaginary + chirps[chirp].imaginary;
        }
    }
    return true;
}

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNCTION_OPTIONS(fp2_dss_doppler_twiddles, "--opt_for_speed=1")
#endif
size_t fp2_dss_doppler_twiddles(uint16_t bin_count, Fp2DssComplex *twiddles, size_t capacity) {
    if (bin_count < 4 || (bin_count & (bin_count - 1))) {
        return 0;
    }

    double reciprocal = 1.0;
    uint32_t radix = bin_count;
    for (; radix > 4; radix >>= 2) {
        reciprocal *= 0.25;
    }
    reciprocal *= radix == 4 ? 0.25 : 0.5;
    // The native table includes one extra identity triple for a final radix four.
    const size_t count = bin_count - (radix == 4 ? 1 : 2);
    if (!twiddles || capacity < count) {
        return 0;
    }

    // The initializer uses the table angles derived from decimal 3.141592654.
    const double phase_scale[] = {
        0x1.921fb54524550p+2,
        0x1.921fb54524550p+3,
        0x1.2d97c7f3db3fcp+4,
    };
    const uint32_t quarter = bin_count >> 2;
    Fp2DssComplex *const first_stage = twiddles;
#if defined(__TI_COMPILER_VERSION__)
#pragma UNROLL(1)
#endif
    for (uint32_t offset = 0; offset < quarter; ++offset) {
        const double fraction_of_turn = (double)offset * reciprocal;
#if defined(__TI_COMPILER_VERSION__)
#pragma UNROLL(1)
#endif
        for (unsigned branch = 0; branch < 3; ++branch) {
            const double angle = fraction_of_turn * phase_scale[branch];
#if defined(__TI_COMPILER_VERSION__)
#pragma UNROLL(2)
#endif
            for (unsigned component = 0; component < 2; ++component) {
                const double argument = component ? angle : angle + 0x1.921fb54442d18p+0;
                const double half_turns = argument * 0x1.45f306dc9c883p-2;
                // These table angles give half_turns in [0, 2). A signed
                // conversion uses DPTRUNC instead of the unsigned ABI helper.
                int nearest = (int)half_turns;
                const double fraction = half_turns - (double)nearest;
                if (fraction > 0.5 || (fraction == 0.5 && (nearest & 1))) {
                    ++nearest;
                }
                // The reduction and polynomial order fix the rounding.
                const double reduced = (argument - (double)nearest * 0x1.9220000000000p+1) -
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
                const float result = (float)((nearest & 1) ? -value : value);
                if (component) {
                    twiddles->imaginary = result;
                } else {
                    twiddles->real = result;
                }
            }
            ++twiddles;
        }
    }
    // Subsequent stages use a subset of the very same offset/branch angles.
    for (uint32_t step = 4; step <= quarter; step <<= 2) {
        for (uint32_t offset = 0; offset < quarter; offset += step) {
#if defined(__TI_COMPILER_VERSION__)
#pragma UNROLL(1)
#endif
            for (unsigned branch = 0; branch < 3; ++branch) {
                *twiddles++ = first_stage[3 * offset + branch];
            }
        }
    }
    return count;
}

static inline Fp2DssComplex add(Fp2DssComplex left, Fp2DssComplex right) {
    return (Fp2DssComplex){left.real + right.real, left.imaginary + right.imaginary};
}

static inline Fp2DssComplex subtract(Fp2DssComplex left, Fp2DssComplex right) {
    return (Fp2DssComplex){left.real - right.real, left.imaginary - right.imaginary};
}

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(radix_four)
#endif
static inline void radix_four(const Fp2DssComplex *samples, uint32_t stride, Fp2DssComplex bins[4]) {
    const Fp2DssComplex even_sum = add(samples[0], samples[2 * stride]);
    const Fp2DssComplex odd_sum = add(samples[stride], samples[3 * stride]);
    const Fp2DssComplex even_difference = subtract(samples[0], samples[2 * stride]);
    const Fp2DssComplex odd_difference = subtract(samples[stride], samples[3 * stride]);
    bins[0] = add(even_sum, odd_sum);
    bins[1] = (Fp2DssComplex){
        even_difference.real + odd_difference.imaginary,
        even_difference.imaginary - odd_difference.real,
    };
    bins[2] = subtract(even_sum, odd_sum);
    bins[3] = (Fp2DssComplex){
        even_difference.real - odd_difference.imaginary,
        even_difference.imaginary + odd_difference.real,
    };
}

static inline Fp2DssComplex apply_twiddle(Fp2DssComplex value, Fp2DssComplex weight) {
    return (Fp2DssComplex){
        value.real * weight.real + value.imaginary * weight.imaginary,
        value.imaginary * weight.real - value.real * weight.imaginary,
    };
}

// Disjoint quarter spans expose independent butterflies to the software pipeliner.
static void weighted_stage(Fp2DssComplex *restrict s0, Fp2DssComplex *restrict s1,
                           Fp2DssComplex *restrict s2, Fp2DssComplex *restrict s3,
                           const Fp2DssComplex *restrict weights, unsigned quarter) {
    for (unsigned j = 0; j < quarter; ++j) {
        const Fp2DssComplex a = s0[j], b = s1[j], c = s2[j], d = s3[j];
        const Fp2DssComplex even_sum = add(a, c), odd_sum = add(b, d);
        const Fp2DssComplex even_difference = subtract(a, c), odd_difference = subtract(b, d);
        const Fp2DssComplex first = {
            even_difference.real + odd_difference.imaginary,
            even_difference.imaginary - odd_difference.real,
        };
        const Fp2DssComplex third = {
            even_difference.real - odd_difference.imaginary,
            even_difference.imaginary + odd_difference.real,
        };
        s0[j] = add(even_sum, odd_sum);
        s1[j] = apply_twiddle(subtract(even_sum, odd_sum), weights[3 * j + 1]);
        s2[j] = apply_twiddle(first, weights[3 * j]);
        s3[j] = apply_twiddle(third, weights[3 * j + 2]);
    }
}

static inline uint32_t reverse_bits(uint32_t value, unsigned digits) {
#if defined(__TI_COMPILER_VERSION__)
    return _bitr(value) >> (32 - digits);
#else
    uint32_t reversed = 0;
    for (unsigned bit = 0; bit < digits; ++bit, value >>= 1) {
        reversed = (reversed << 1) | (value & 1);
    }
    return reversed;
#endif
}

bool fp2_dss_doppler_fft(Fp2DssComplex *restrict chirps, uint16_t bin_count,
                         const Fp2DssComplex *restrict twiddles, Fp2DssComplex *restrict spectrum) {
    if (bin_count < 8 || (bin_count & (bin_count - 1))) {
        return false;
    }

    uint32_t span = bin_count;
    for (; span > 4; span >>= 2) {
        const uint32_t quarter = span >> 2;
        for (uint32_t base = 0; base < bin_count; base += span) {
            weighted_stage(chirps + base, chirps + base + quarter,
                           chirps + base + 2 * quarter, chirps + base + 3 * quarter,
                           twiddles, quarter);
        }
        twiddles += 3 * quarter;
    }

    const uint32_t quarter = bin_count >> 2;
    unsigned digits = 0;
    for (unsigned remaining = quarter; remaining > 1; remaining >>= 1) {
        ++digits;
    }
    Fp2DssComplex *restrict out0 = spectrum;
    Fp2DssComplex *restrict out1 = spectrum + quarter;
    Fp2DssComplex *restrict out2 = spectrum + 2 * quarter;
    Fp2DssComplex *restrict out3 = spectrum + 3 * quarter;
    if (span == 4) {
        for (uint32_t group = 0; group < quarter; ++group) {
            const uint32_t reversed = reverse_bits(group, digits);
            const Fp2DssComplex *samples = &chirps[4 * group];
            Fp2DssComplex bins[4];
            radix_four(samples, 1, bins);
            out0[reversed] = bins[0];
            out1[reversed] = bins[1];
            out2[reversed] = bins[2];
            out3[reversed] = bins[3];
        }
    } else {
        for (uint32_t group = 0; group < quarter; ++group) {
            const uint32_t reversed = reverse_bits(group, digits);
            const Fp2DssComplex *samples = &chirps[4 * group];
            Fp2DssComplex bins[4];
            bins[0] = add(samples[0], samples[1]);
            bins[1] = add(samples[2], samples[3]);
            bins[2] = subtract(samples[0], samples[1]);
            bins[3] = subtract(samples[2], samples[3]);
            out0[reversed] = bins[0];
            out1[reversed] = bins[1];
            out2[reversed] = bins[2];
            out3[reversed] = bins[3];
        }
    }
    return true;
}

uint16_t fp2_dss_doppler_power(const Fp2DssComplex *restrict spectrum, uint16_t bin_count, float *restrict power) {
    float peak_power = 0.0f;
    uint16_t peak_bin = 0;
    for (uint16_t bin = 0; bin < bin_count; ++bin) {
        const float real = spectrum[bin].real;
        const float imaginary = spectrum[bin].imaginary;
        const float magnitude_squared = real * real + imaginary * imaginary;
        power[bin] = magnitude_squared;
        if (magnitude_squared > peak_power) {
            peak_power = magnitude_squared;
            peak_bin = bin;
        }
    }
    return peak_bin;
}
