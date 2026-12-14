/* Scalar, strictly ordered reference implementations. Keep them simple: the
   tuned kernels in radar/ are checked bit for bit against this file. */
#include "dss_modes_reference.h"

/* dss_fall_cfar.c */
#include "dss_fall_cfar.h"

enum { BINS = FP2_DSS_FALL_INPUT_WIDTH };

static int32_t dss_fall_cfar_signed_word(uint32_t word) {
    return (int32_t)(word & INT32_MAX) + ((word >> 31) != 0 ? INT32_MIN : 0);
}

static uint32_t dss_fall_cfar_absolute_word(int32_t sample) {
    if (sample == INT32_MIN) {
        return INT32_MAX;
    }
    return (uint32_t)(sample < 0 ? -sample : sample);
}

void ref_fp2_dss_fall_cfar_magnitudes(const Fp2DssFallQ31 spectrum[BINS], int32_t magnitudes[BINS]) {
    for (unsigned bin = 0; bin < BINS; ++bin) {
        const Fp2DssFallQ31 sample = spectrum[bin ^ (BINS / 2)];
        const uint32_t imaginary = dss_fall_cfar_absolute_word(sample.imaginary);
        const uint32_t real = dss_fall_cfar_absolute_word(sample.real);
        const uint32_t larger = imaginary > real ? imaginary : real;
        const uint32_t smaller = imaginary > real ? real : imaginary;
        magnitudes[bin] = dss_fall_cfar_signed_word(larger + ((3 * smaller) >> 3));
    }
}

static uint32_t dss_fall_cfar_integral_at(const uint32_t *integral, int rows, int range, int bin) {
    if (range < 0 || bin < 0) {
        return 0;
    }
    const int row = range < rows ? range : rows - 1;
    const int column = bin < BINS ? bin : BINS - 1;
    return integral[row * BINS + column];
}

static uint32_t dss_fall_cfar_rectangle(const uint32_t *integral, int rows, int range, int bin,
                           int range_radius, int bin_radius) {
    const int last_range = range + range_radius;
    const int last_bin = bin + bin_radius;
    const int prior_range = range - range_radius - 1;
    const int prior_bin = bin - bin_radius - 1;
    return dss_fall_cfar_integral_at(integral, rows, last_range, last_bin) +
           dss_fall_cfar_integral_at(integral, rows, prior_range, prior_bin) -
           dss_fall_cfar_integral_at(integral, rows, last_range, prior_bin) -
           dss_fall_cfar_integral_at(integral, rows, prior_range, last_bin);
}

bool ref_fp2_dss_fall_cfar(const int32_t *magnitudes, uint32_t *integral,
                        uint8_t *mask, uint16_t range_count) {
    if (magnitudes == NULL || integral == NULL || mask == NULL ||
        range_count == 0 || range_count > FP2_DSS_FALL_INPUT_HEIGHT) {
        return false;
    }
    const uint32_t *previous = NULL;
    uint32_t *row = integral;
    const int32_t *magnitude = magnitudes;
    for (uint16_t range = 0; range < range_count; ++range) {
        uint32_t sum = 0;
        for (int bin = 0; bin < BINS; ++bin) {
            sum += (uint32_t)magnitude[bin];
            row[bin] = sum + (previous == NULL ? 0 : previous[bin]);
        }
        previous = row;
        row += BINS;
        magnitude += BINS;
    }

    // pow(5e-5, -1.0 / 464.0) - 1.0, evaluated in double precision.
    const double scale = 0x1.61744395e8c40p-6;
    for (int range = 0; range < range_count; ++range) {
        for (int bin = 0; bin < BINS; ++bin) {
            const uint32_t noise = dss_fall_cfar_rectangle(integral, range_count, range, bin, 14, 10) -
                                   dss_fall_cfar_rectangle(integral, range_count, range, bin, 6, 4);
            const int32_t threshold = (int32_t)((double)(float)dss_fall_cfar_signed_word(noise) * scale);
            const int cell = range * BINS + bin;
            mask[cell] = magnitudes[cell] > threshold ? UINT8_MAX : 0;
        }
    }
    return true;
}

/* dss_fall_fft.c */
#include "dss_fall_fft.h"

_Static_assert(sizeof(Fp2DssFallQ31) == 8, "complex Q31 sample must be 8 bytes");

static int32_t dss_fall_fft_signed_word(uint32_t bits) {
    const int32_t low = (int32_t)(bits & INT32_MAX);
    return low + ((bits >> 31) ? INT32_MIN : 0);
}

static Fp2DssFallQ31 dss_fall_fft_add(Fp2DssFallQ31 left, Fp2DssFallQ31 right) {
    return (Fp2DssFallQ31){
        dss_fall_fft_signed_word((uint32_t)left.imaginary + (uint32_t)right.imaginary),
        dss_fall_fft_signed_word((uint32_t)left.real + (uint32_t)right.real),
    };
}

static Fp2DssFallQ31 dss_fall_fft_subtract(Fp2DssFallQ31 left, Fp2DssFallQ31 right) {
    return (Fp2DssFallQ31){
        dss_fall_fft_signed_word((uint32_t)left.imaginary - (uint32_t)right.imaginary),
        dss_fall_fft_signed_word((uint32_t)left.real - (uint32_t)right.real),
    };
}

static int32_t dss_fall_fft_multiply_q31(int32_t value, int32_t coefficient) {
    // SMPY32 keeps the high product bits and saturates its sole overflow.
    const int64_t product = (int64_t)value * coefficient;
    if (product == (INT64_C(1) << 62)) {
        return INT32_MAX;
    }
    return dss_fall_fft_signed_word((uint32_t)((uint64_t)product >> 31));
}

Fp2DssFallQ31 ref_fp2_dss_fall_q31_rotate(Fp2DssFallQ31 bin, Fp2DssFallQ31 weight) {
    const int32_t imag_cos = dss_fall_fft_multiply_q31(bin.imaginary, weight.real);
    const int32_t real_sin = dss_fall_fft_multiply_q31(bin.real, weight.imaginary);
    const int32_t real_cos = dss_fall_fft_multiply_q31(bin.real, weight.real);
    const int32_t imag_sin = dss_fall_fft_multiply_q31(bin.imaginary, weight.imaginary);
    return (Fp2DssFallQ31){
        dss_fall_fft_signed_word((uint32_t)imag_cos + (uint32_t)real_sin),
        dss_fall_fft_signed_word((uint32_t)real_cos - (uint32_t)imag_sin),
    };
}

static void dss_fall_fft_radix_four(const Fp2DssFallQ31 *samples, size_t quarter, Fp2DssFallQ31 bins[4]) {
    const Fp2DssFallQ31 even_sum = dss_fall_fft_add(samples[0], samples[2 * quarter]);
    const Fp2DssFallQ31 odd_sum = dss_fall_fft_add(samples[quarter], samples[3 * quarter]);
    const Fp2DssFallQ31 even_difference = dss_fall_fft_subtract(samples[0], samples[2 * quarter]);
    const Fp2DssFallQ31 odd_difference = dss_fall_fft_subtract(samples[quarter], samples[3 * quarter]);
    const Fp2DssFallQ31 perpendicular = {
        odd_difference.real,
        dss_fall_fft_signed_word(0u - (uint32_t)odd_difference.imaginary),
    };
    bins[0] = dss_fall_fft_add(even_sum, odd_sum);
    bins[1] = dss_fall_fft_add(even_difference, perpendicular);
    bins[2] = dss_fall_fft_subtract(even_sum, odd_sum);
    bins[3] = dss_fall_fft_subtract(even_difference, perpendicular);
}

bool ref_fp2_dss_fall_fft(Fp2DssFallQ31 *output, Fp2DssFallQ31 *work,
                     const Fp2DssFallQ31 *twiddles, uint16_t count) {
    if (output == NULL || work == NULL || twiddles == NULL ||
        count < 8 || count > 1024 || (count & (count - 1)) != 0) {
        return false;
    }

    size_t span = count;
    for (; span > 4; span >>= 2) {
        const size_t quarter = span >> 2;
        for (size_t base = 0; base < count; base += span) {
            for (size_t offset = 0; offset < quarter; ++offset) {
                Fp2DssFallQ31 *samples = work + base + offset;
                const Fp2DssFallQ31 *weights = twiddles + 3 * offset;
                Fp2DssFallQ31 bins[4];
                dss_fall_fft_radix_four(samples, quarter, bins);
                samples[0] = bins[0];
                samples[quarter] = ref_fp2_dss_fall_q31_rotate(bins[1], weights[0]);
                samples[2 * quarter] = ref_fp2_dss_fall_q31_rotate(bins[2], weights[1]);
                samples[3 * quarter] = ref_fp2_dss_fall_q31_rotate(bins[3], weights[2]);
            }
        }
        twiddles += 3 * quarter;
    }

    // The final butterflies scatter to natural frequency order.
    const size_t groups = span == 4 ? count >> 2 : count >> 1;
    for (size_t group = 0; group < groups; ++group) {
        size_t index = 0;
        size_t digits = group;
        for (size_t remaining = groups; remaining > 1; remaining >>= 2, digits >>= 2) {
            index = (index << 2) | (digits & 3);
        }

        const Fp2DssFallQ31 *samples = work + span * group;
        if (span == 4) {
            Fp2DssFallQ31 bins[4];
            dss_fall_fft_radix_four(samples, 1, bins);
            for (size_t bin = 0; bin < 4; ++bin) {
                output[index + bin * groups] = bins[bin];
            }
        } else {
            output[index] = dss_fall_fft_add(samples[0], samples[1]);
            output[index + groups] = dss_fall_fft_subtract(samples[0], samples[1]);
        }
    }
    return true;
}

/* dss_fall_angle.c */
#include "dss_fall_angle.h"
#include "dss_math.h"

_Static_assert(sizeof(Fp2DssFallSteering) == 4, "packed angle steering pair must be 4 bytes");

static int32_t dss_fall_angle_signed_word(uint32_t bits) {
    const int32_t low = (int32_t)(bits & INT32_MAX);
    return low + ((bits >> 31) ? INT32_MIN : 0);
}

static uint32_t dss_fall_angle_rounded_product(int16_t coefficient, int32_t value) {
    // MPY2IR adds half a Q15 unit before shifting and saturates its sole overflow.
    const int64_t product = (int64_t)coefficient * value + 16384;
    if (product >= (INT64_C(1) << 46)) {
        return INT32_MAX;
    }
    return (uint32_t)((uint64_t)product >> 15);
}

Fp2DssFallQ31 ref_fp2_dss_fall_angle_rotate(Fp2DssFallQ31 sample, Fp2DssFallSteering weight) {
    const uint32_t low = dss_fall_angle_rounded_product(weight.cosine, sample.imaginary) -
                         dss_fall_angle_rounded_product(weight.sine, sample.real);
    const uint32_t high = dss_fall_angle_rounded_product(weight.sine, sample.imaginary) +
                          dss_fall_angle_rounded_product(weight.cosine, sample.real);
    return (Fp2DssFallQ31){dss_fall_angle_signed_word(low), dss_fall_angle_signed_word(high)};
}

void ref_fp2_dss_fall_angle_accumulate(Fp2DssFallQ31 spectrum[FP2_DSS_FALL_ANGLE_BINS],
                                   const Fp2DssFallSteering steering[FP2_DSS_FALL_ANGLE_BINS],
                                   const Fp2DssFallQ31 *sample) {
    for (size_t bin = 0; bin < FP2_DSS_FALL_ANGLE_BINS; ++bin) {
        const Fp2DssFallQ31 rotated = ref_fp2_dss_fall_angle_rotate(*sample, steering[bin]);
        spectrum[bin].imaginary = dss_fall_angle_signed_word((uint32_t)spectrum[bin].imaginary + (uint32_t)rotated.imaginary);
        spectrum[bin].real = dss_fall_angle_signed_word((uint32_t)spectrum[bin].real + (uint32_t)rotated.real);
    }
}

uint16_t ref_fp2_dss_fall_angle_peak(const Fp2DssFallQ31 spectrum[FP2_DSS_FALL_ANGLE_BINS],
                                  float power[FP2_DSS_FALL_ANGLE_BINS], float *maximum) {
    float best[2] = {0.0f, 0.0f};
    uint16_t peak[2] = {0, 0};
    for (uint16_t bin = 0; bin < FP2_DSS_FALL_ANGLE_BINS; ++bin) {
        const float imaginary = (float)spectrum[bin].imaginary;
        const float real = (float)spectrum[bin].real;
        const float magnitude_squared = imaginary * imaginary + real * real;
        power[bin] = magnitude_squared;
        const unsigned parity = bin & 1;
        if (magnitude_squared > best[parity]) {
            best[parity] = magnitude_squared;
            peak[parity] = bin;
        }
    }
    const unsigned parity = best[0] > best[1] ? 0 : 1;
    *maximum = best[parity];
    return peak[parity];
}

static float dss_fall_angle_arcsine_polynomial(float x) {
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

bool ref_fp2_dss_fall_angle_project(float azimuth_ratio, uint16_t elevation_bin,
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
        angle = 0x1.921fb6p+0f - dss_fall_angle_arcsine_polynomial(complement);
    } else {
        angle = dss_fall_angle_arcsine_polynomial(magnitude);
    }
    *azimuth = azimuth_ratio < 0.0f ? -angle : angle;
    *elevation = (float)(((double)elevation_bin - 86.0) * 0x1.1df46a2529d39p-6);
    return true;
}

float ref_fp2_dss_fall_angle_score(float power) {
#ifdef __TMS320C6X__
    if (power == 0.0f) {
        return 0.0f;
    }
    const double value = power;
    double reciprocal;
    __asm__("rsqrdp .S1 %P1:%p1,%P0:%p0\n\tnop 1" : "=a"(reciprocal) : "a"(value));
    for (unsigned i = 0; i < 3; ++i) {
        reciprocal += reciprocal * (0.5 - ((value * reciprocal) * 0.5) * reciprocal);
    }
    const double root = value * reciprocal;
    return (float)(root + root * (0.5 - ((0.5 * root) * reciprocal)));
#else
    return (float)sqrt((double)power);
#endif
}

/* dss_fall_conv.c */
#include "dss_fall_conv.h"

void ref_fp2_dss_fall_conv(float *output, const float *input, size_t width, size_t height,
                       size_t input_channels, size_t kernel, size_t output_channels,
                       const float *weights, const float *biases) {
    const size_t output_width = width - kernel + 1;
    const size_t output_height = height - kernel + 1;
    const size_t input_plane = width * height;
    const size_t taps = input_channels * kernel * kernel;

    for (size_t filter = 0; filter < output_channels; ++filter) {
        const float *const filter_weights = weights + filter * taps;
        const float bias = biases[filter];
        for (size_t y = 0; y < output_height; ++y) {
            for (size_t x = 0; x < output_width; ++x) {
                const float *coefficient = filter_weights;
                float sum = bias;
                for (size_t channel = 0; channel < input_channels; ++channel) {
                    const float *const patch = input + channel * input_plane + y * width + x;
                    for (size_t ky = 0; ky < kernel; ++ky) {
                        const float *const row = patch + ky * width;
                        for (size_t kx = 0; kx < kernel; ++kx) {
                            sum += row[kx] * *coefficient++;
                        }
                    }
                }
                *output++ = sum > 0.0f ? sum : 0.0f;
            }
        }
    }
}

/* dss_fall_network.c */
#include "dss_fall_network.h"

#include "dss_fall_conv.h"
#include "dss_fall_tensor.h"

_Static_assert(sizeof(Fp2DssFallModel) == FP2_DSS_FALL_MODEL_BYTES, "Unexpected fall model size");
_Static_assert(offsetof(Fp2DssFallModel, conv2) == 624, "Unexpected conv2 offsets");
_Static_assert(offsetof(Fp2DssFallModel, conv3) == 3040, "Unexpected conv3 offsets");
_Static_assert(offsetof(Fp2DssFallModel, dense1) == 4080, "Unexpected dense1 offsets");
_Static_assert(offsetof(Fp2DssFallModel, dense2) == 26640, "Unexpected dense2 offsets");

void ref_fp2_dss_fall_dense_relu(float *output, const float *input, size_t inputs, size_t outputs,
                             const float *weights, const float *biases) {
    for (size_t row = 0; row < outputs; ++row) {
        float value = 0.0f;
        const float *row_weights = weights + row * inputs;
        for (size_t col = 0; col < inputs; ++col) {
            value += input[col] * row_weights[col];
        }
        value += biases[row];
        output[row] = value > 0.0f ? value : 0.0f;
    }
}

void ref_fp2_dss_fall_infer(Fp2DssFallNetworkWorkspace *workspace, const Fp2DssFallModel *model,
                        float input[FP2_DSS_FALL_INPUT_FLOATS], float output[2]) {
    float *convolution = workspace->convolution;
    float *pooled = workspace->pooled;

    ref_fp2_dss_fall_normalize(input, FP2_DSS_FALL_INPUT_FLOATS);
    ref_fp2_dss_fall_conv(convolution, input, 64, 80, 1, 5, 6, model->conv1, model->bias1);
    ref_fp2_dss_fall_pool2x2(convolution, 60, 76, 6, pooled);
    ref_fp2_dss_fall_conv(convolution, pooled, 30, 38, 6, 5, 4, model->conv2, model->bias2);
    ref_fp2_dss_fall_pool2x2(convolution, 26, 34, 4, pooled);
    ref_fp2_dss_fall_conv(convolution, pooled, 13, 17, 4, 4, 4, model->conv3, model->bias3);
    ref_fp2_dss_fall_pool2x2(convolution, 10, 14, 4, pooled);
    ref_fp2_dss_fall_dense_relu(convolution, pooled, 140, 40, model->dense1, model->bias4);
    ref_fp2_dss_fall_dense_relu(output, convolution, 40, 2, model->dense2, model->bias5);
}

/* dss_fall_tensor.c */
#include "dss_fall_tensor.h"

#include <float.h>

void ref_fp2_dss_fall_pool2x2(const float *input, size_t width, size_t height,
                         size_t channels, float *output) {
    const size_t input_plane = width * height;
    for (size_t channel = 0; channel < channels; ++channel) {
        const float *plane = input + channel * input_plane;
        for (size_t row = 0; row < height / 2; ++row) {
            const float *top = plane + (2 * row) * width;
            const float *bottom = top + width;
            for (size_t column = 0; column < width / 2; ++column) {
                const size_t left = 2 * column;
                float peak = top[left];
                peak = peak > top[left + 1] ? peak : top[left + 1];
                peak = peak > bottom[left] ? peak : bottom[left];
                peak = peak > bottom[left + 1] ? peak : bottom[left + 1];
                *output++ = peak;
            }
        }
    }
}

void ref_fp2_dss_fall_normalize(float *input, size_t count) {
    float minimum = FLT_MAX;
    float maximum = FLT_MIN;
    for (size_t index = 0; index < count; ++index) {
        const float sample = input[index];
        if (sample < minimum) {
            minimum = sample;
        }
        if (sample > maximum) {
            maximum = sample;
        }
    }
    const float span = maximum - minimum;
    // Keep the division at double precision through the reciprocal before
    // rounding to the single-precision scale used by the DSP.
    const volatile double reciprocal =
        span == 0.0f ? __builtin_inf() : span > FLT_MAX ? 0.0 : 1.0 / (double)span;
    const float scale = (float)reciprocal;
    for (size_t index = 0; index < count; ++index) {
        input[index] = (input[index] - minimum) * scale;
    }
}

/* dss_fall_input.c */
#include "dss_fall_input.h"

#include "dss_math.h"

static int16_t dss_fall_input_remove_background(int16_t sample, int32_t sum, unsigned shift) {
    const uint16_t low = (uint16_t)(sample - (sum >> shift));
    return (int16_t)(low <= INT16_MAX ? low : (int32_t)low - 65536);
}

bool ref_fp2_dss_fall_condition_chirps(const int16_t *samples, uint16_t history_count,
                                    uint16_t chirp_count, int16_t *conditioned) {
    if (samples == NULL || conditioned == NULL || history_count == 0 || chirp_count == 0 ||
        (history_count & (history_count - 1)) != 0) {
        return false;
    }

    unsigned shift = 0;
    for (unsigned count = history_count; count > 1; count >>= 1) {
        ++shift;
    }

    const size_t history_halfwords = (size_t)history_count * 2;
    int32_t first_sum = 0;
    int32_t second_sum = 0;
    for (size_t offset = 0; offset < history_halfwords; offset += 2) {
        first_sum += samples[offset];
        second_sum += samples[offset + 1];
    }

    const int16_t *current = samples + history_halfwords;
    for (size_t offset = 0; offset < (size_t)chirp_count * 2; offset += 2) {
        const int16_t first = current[offset];
        const int16_t second = current[offset + 1];
        conditioned[offset] = dss_fall_input_remove_background(first, first_sum, shift);
        conditioned[offset + 1] = dss_fall_input_remove_background(second, second_sum, shift);
        first_sum += (int32_t)first - samples[offset];
        second_sum += (int32_t)second - samples[offset + 1];
    }
    return true;
}

void ref_fp2_dss_fall_add_power(float *power, const Fp2DssFallQ31 *fft, size_t count) {
    for (size_t bin = 0; bin < count; ++bin) {
        const float first = (float)fft[bin].imaginary;
        const float second = (float)fft[bin].real;
        const float antenna_power = first * first + second * second;
        power[bin] += antenna_power;
    }
}

void ref_fp2_dss_fall_magnitude_row(float *output, const float *power, size_t count) {
    for (size_t bin = 0; bin < count; ++bin) {
        const float value = power[bin];
        if (value == 0.0f) {
            output[bin] = 0.0f;
            continue;
        }
        float estimate = inverse_sqrt_estimate(value);
        for (size_t i = 0; i < 2; ++i) {
            const float correction = 0.5f - ((value * estimate) * 0.5f) * estimate;
            estimate += estimate * correction;
        }
        const float product = value * estimate;
        output[bin] = product + product * (0.5f - (product * 0.5f) * estimate);
    }
}

/* dss_fall_window.c */
#include "dss_fall_window.h"
#include "dss_math.h"

size_t ref_fp2_dss_fall_window_coefficients(uint16_t sample_count, int32_t *half_window,
                                        size_t capacity) {
    const size_t count = sample_count / 2;
    if (!count || sample_count % 4 || capacity < count || !half_window) {
        return 0;
    }
    fp2_dss_hann_coefficients(sample_count, NULL, half_window);
    return count;
}

#ifndef __TMS320C6X__
static int32_t dss_fall_window_apply_weight(int16_t lane, int32_t coefficient) {
    const int64_t rounded = ((int64_t)lane * coefficient + INT64_C(0x4000)) >> 15;
    return rounded > INT32_MAX ? INT32_MAX : (int32_t)rounded;
}
#endif

static Fp2DssFallQ31 dss_fall_window_apply_pair(const int16_t *sample, int32_t coefficient) {
#ifdef __TMS320C6X__
    const uint32_t packed = (uint16_t)sample[0] | (uint32_t)(uint16_t)sample[1] << 16;
    uint64_t result;
    // The compiler cannot schedule the instruction's three delay slots.
    __asm__("mpy2ir .M1 %1,%2,%0\n\tnop 3"
            : "=a"(result) : "a"(packed), "a"(coefficient));
    return (Fp2DssFallQ31){(int32_t)result, (int32_t)(result >> 32)};
#else
    return (Fp2DssFallQ31){
        .imaginary = dss_fall_window_apply_weight(sample[0], coefficient),
        .real = dss_fall_window_apply_weight(sample[1], coefficient),
    };
#endif
}

bool ref_fp2_dss_fall_window_apply(const int16_t *input, const int32_t *half_window,
                               uint16_t sample_count, Fp2DssFallQ31 *output) {
    if (!sample_count || sample_count % 4 || !input || !half_window || !output) {
        return false;
    }
    for (size_t i = 0; i < sample_count / 2u; ++i) {
        const size_t last = sample_count - 1 - i;
        const int32_t coefficient = half_window[i];
        output[i] = dss_fall_window_apply_pair(input + 2 * i, coefficient);
        output[last] = dss_fall_window_apply_pair(input + 2 * last, coefficient);
    }
    return true;
}

/* dss_fall_motion.c */
#include "dss_fall_motion.h"

static int16_t dss_fall_motion_subtract_mean(int16_t sample, int32_t mean) {
    const int32_t difference = (int32_t)sample - mean;
    if (difference > INT16_MAX) {
        return INT16_MAX;
    }
    return difference < INT16_MIN ? INT16_MIN : (int16_t)difference;
}

void ref_fp2_dss_fall_motion_condition(const Fp2DssIq16 *chirps, size_t stride,
                                    int16_t output[2 * FP2_DSS_FALL_INPUT_WIDTH]) {
    enum { CHIRPS = FP2_DSS_FALL_INPUT_WIDTH };
    int32_t imaginary_sum = CHIRPS / 2;
    int32_t real_sum = CHIRPS / 2;
    for (size_t chirp = 0; chirp < CHIRPS; ++chirp) {
        const Fp2DssIq16 sample = chirps[chirp * stride];
        imaginary_sum += sample.imaginary;
        real_sum += sample.real;
    }
    const int32_t imaginary_mean = imaginary_sum >> 6;
    const int32_t real_mean = real_sum >> 6;
    for (size_t chirp = 0; chirp < CHIRPS; ++chirp) {
        const Fp2DssIq16 sample = chirps[chirp * stride];
        output[2 * chirp] = dss_fall_motion_subtract_mean(sample.imaginary, imaginary_mean);
        output[2 * chirp + 1] = dss_fall_motion_subtract_mean(sample.real, real_mean);
    }
}

bool ref_fp2_dss_fall_motion_prepare(const Fp2DssRadarCube *cube,
                                 Fp2DssIq16 *conditioned, size_t capacity) {
    enum { ROWS = FP2_RADAR_FALL_PRESENCE_BINS, BINS = FP2_DSS_FALL_INPUT_WIDTH };
    const size_t stride = ROWS * FP2_RADAR_ANTENNAS;
    if (cube == NULL || cube->bins == NULL || conditioned == NULL ||
        cube->range_count != ROWS || cube->antenna_count != FP2_RADAR_ANTENNAS ||
        cube->loop_count < BINS || cube->capacity < stride * cube->loop_count ||
        capacity < stride * BINS) {
        return false;
    }

    // Mode 8 initializes clutter conditioning to level 3.
    // Its sensitivity mailbox handler is an immediate return.
    int16_t lanes[2 * BINS];
    for (size_t range = 0; range < ROWS; ++range) {
        for (size_t antenna = 0; antenna < FP2_RADAR_ANTENNAS; ++antenna) {
            ref_fp2_dss_fall_motion_condition(cube->bins + antenna * ROWS + range, stride, lanes);
            for (size_t chirp = 0; chirp < BINS; ++chirp) {
                *conditioned++ = (Fp2DssIq16){.imaginary = lanes[2 * chirp], .real = lanes[2 * chirp + 1]};
            }
        }
    }
    return true;
}

bool ref_fp2_dss_fall_motion_update(const Fp2DssRadarCube *cube,
                                 const Fp2DssFallDopplerCoefficients *coefficients,
                                 Fp2DssFallDopplerScratch *scratch,
                                 Fp2DssFallPresence *presence) {
    enum { ROWS = FP2_RADAR_FALL_PRESENCE_BINS, BINS = FP2_DSS_FALL_INPUT_WIDTH };
    if (cube == NULL || cube->bins == NULL || coefficients == NULL || scratch == NULL ||
        presence == NULL || cube->range_count != ROWS || cube->loop_count < BINS ||
        cube->antenna_count == 0 || cube->antenna_count > FP2_RADAR_ANTENNAS ||
        (cube->antenna_count & 1) != 0) {
        return false;
    }
    const size_t stride = ROWS * (size_t)cube->antenna_count;
    if (cube->capacity < stride * cube->loop_count) {
        return false;
    }

    fp2_dss_fall_presence_begin(presence);
    float power[BINS];
    for (size_t range = 0; range + 1 < ROWS; ++range) {
        for (size_t bin = 0; bin < BINS; ++bin) {
            power[bin] = 0.0f;
        }
        for (size_t antenna = 0; antenna < cube->antenna_count; ++antenna) {
            const Fp2DssIq16 *chirps = cube->bins + antenna * ROWS + range;
            ref_fp2_dss_fall_motion_condition(chirps, stride, scratch->conditioned);
            if (!fp2_dss_fall_doppler_add_conditioned_power(coefficients, scratch, power)) {
                return false;
            }
        }
        // The DMA source is reset to the current range before advancing the
        // presence bin. The first range contributes to both first bins.
        if (range == 0) {
            fp2_dss_fall_presence_bin(presence, 0, power, BINS);
        }
        fp2_dss_fall_presence_bin(presence, range + 1, power, BINS);
    }
    return true;
}

/* dss_fall_static.c */
#include "dss_fall_static.h"

void ref_fp2_dss_fall_static_reset(Fp2DssFallStaticHistory *history) {
    for (size_t frame = 0; frame < FP2_DSS_FALL_STATIC_FRAMES; ++frame) {
        for (size_t cell = 0; cell < FP2_DSS_FALL_STATIC_CELLS; ++cell) {
            history->planes[frame][cell] = (Fp2DssIq16){0};
        }
    }
    history->oldest = 0;
}

static int16_t dss_fall_static_subtract_mean(int16_t sample, int32_t mean) {
    const int32_t difference = (int32_t)sample - mean;
    if (difference > INT16_MAX) {
        return INT16_MAX;
    }
    return difference < INT16_MIN ? INT16_MIN : (int16_t)difference;
}

bool ref_fp2_dss_fall_static_prepare(const Fp2DssRadarCube *cube,
                                 Fp2DssFallStaticHistory *history,
                                 Fp2DssIq16 *conditioned, size_t capacity) {
    enum { RANGES = FP2_DSS_FALL_INPUT_HEIGHT, CELLS = FP2_DSS_FALL_STATIC_CELLS };
    if (cube == NULL || cube->bins == NULL || history == NULL || conditioned == NULL ||
        cube->range_count != RANGES || cube->antenna_count != FP2_RADAR_ANTENNAS ||
        cube->loop_count < FP2_DSS_ACTIVE_LOOPS || cube->capacity < (size_t)cube->loop_count * CELLS ||
        capacity < FP2_DSS_FALL_STATIC_SAMPLES || history->oldest >= FP2_DSS_FALL_STATIC_FRAMES) {
        return false;
    }

    for (size_t range = 0; range < RANGES; ++range) {
        for (size_t antenna = 0; antenna < FP2_RADAR_ANTENNAS; ++antenna) {
            const size_t cell = antenna * RANGES + range;
            int32_t imaginary_sum = 0;
            int32_t real_sum = 0;
            for (size_t age = 0; age < FP2_DSS_FALL_STATIC_FRAMES; ++age) {
                const Fp2DssIq16 past = history->planes[age][cell];
                imaginary_sum += past.imaginary;
                real_sum += past.real;
            }
            const int32_t imaginary_mean = imaginary_sum >> 5;
            const int32_t real_mean = real_sum >> 5;
            imaginary_sum = 0;
            real_sum = 0;
            for (size_t chirp = 0; chirp < FP2_DSS_ACTIVE_LOOPS; ++chirp) {
                const Fp2DssIq16 current = cube->bins[chirp * CELLS + cell];
                imaginary_sum += current.imaginary;
                real_sum += current.real;
                *conditioned++ = (Fp2DssIq16){
                    .imaginary = dss_fall_static_subtract_mean(current.imaginary, imaginary_mean),
                    .real = dss_fall_static_subtract_mean(current.real, real_mean),
                };
            }
            history->planes[history->oldest][cell] = (Fp2DssIq16){
                .imaginary = (int16_t)(imaginary_sum >> 6),
                .real = (int16_t)(real_sum >> 6),
            };
        }
    }
    history->oldest = (history->oldest + 1u) % FP2_DSS_FALL_STATIC_FRAMES;
    return true;
}

/* dss_sleep_capon.c */
#include "dss_sleep_capon.h"
#include "dss_math.h"

#ifdef __TMS320C6X__
#include <c6x_intrinsics.h>
#endif

const Fp2DssDirectionGrid ref_fp2_dss_sleep_capon_grid = {
    .elevation_origin = -0x1.5e3a86p-2f,
    .elevation_step = 0x1.a4463ap-6f,
    .azimuth_origin = -0x1.e11f64p-1f,
    .azimuth_step = 0x1.49e9a4p-7f,
};

const uint8_t ref_fp2_dss_sleep_azimuth_order[FP2_DSS_SLEEP_AZIMUTH_ANTENNAS] = {4, 6, 8, 10};

void ref_fp2_dss_sleep_capon_steering(const Fp2RadarPhaseCalibration *calibration,
                                  Fp2DssComplexImRe *azimuth, Fp2DssComplexImRe *elevation) {
    static const int8_t x[] = {-2, -2, -3, -3, 0, 0, -1, -1, -2, -2, -3, -3};
    static const int8_t z[] = {-2, -3, -2, -3, 0, -1, 0, -1, 0, -1, 0, -1};
    Fp2DssComplexImRe phase[FP2_RADAR_ANTENNAS];
    for (unsigned antenna = 0; antenna < FP2_RADAR_ANTENNAS; ++antenna) {
        const float sign = antenna % 2 == 0 ? -1.0f : 1.0f;
        phase[antenna].imaginary = sign * calibration->pairs[antenna].imaginary;
        phase[antenna].real = sign * calibration->pairs[antenna].real;
    }
    fp2_dss_generate_steering(ref_fp2_dss_sleep_capon_grid.azimuth_origin, ref_fp2_dss_sleep_capon_grid.azimuth_step,
                             FP2_DSS_SLEEP_AZIMUTH_BINS, x, FP2_RADAR_ANTENNAS, phase, azimuth);
    fp2_dss_generate_steering(ref_fp2_dss_sleep_capon_grid.elevation_origin, ref_fp2_dss_sleep_capon_grid.elevation_step,
                             FP2_DSS_SLEEP_ELEVATION_BINS, z, FP2_RADAR_ANTENNAS, NULL, elevation);
}

#ifdef __TMS320C6X__
typedef union {
    Fp2DssIq16 sample;
    int32_t word;
} PackedIq16;
#else
static int16_t dss_sleep_capon_clamp_sample(int value) {
    if (value > INT16_MAX) {
        return INT16_MAX;
    }
    if (value < INT16_MIN) {
        return INT16_MIN;
    }
    return (int16_t)value;
}
#endif

static Fp2DssIq16 dss_sleep_capon_add_samples(Fp2DssIq16 left, Fp2DssIq16 right) {
#ifdef __TMS320C6X__
    const PackedIq16 a = {.sample = left}, b = {.sample = right};
    return ((PackedIq16){.word = _sadd2(a.word, b.word)}).sample;
#else
    return (Fp2DssIq16){
        dss_sleep_capon_clamp_sample((int)left.imaginary + right.imaginary),
        dss_sleep_capon_clamp_sample((int)left.real + right.real),
    };
#endif
}

static Fp2DssIq16 dss_sleep_capon_subtract_samples(Fp2DssIq16 left, Fp2DssIq16 right) {
#ifdef __TMS320C6X__
    const PackedIq16 a = {.sample = left}, b = {.sample = right};
    return ((PackedIq16){.word = _ssub2(a.word, b.word)}).sample;
#else
    return (Fp2DssIq16){
        dss_sleep_capon_clamp_sample((int)left.imaginary - right.imaginary),
        dss_sleep_capon_clamp_sample((int)left.real - right.real),
    };
#endif
}

bool ref_fp2_dss_sleep_decode_capon_bpm(Fp2DssIq16 range[FP2_DSS_SLEEP_CAPON_SAMPLES],
                                    uint8_t positive_phase, uint8_t negative_phase) {
    enum { PHYSICAL_CHIRPS = 3, RECEIVERS = 4 };
    if (positive_phase >= PHYSICAL_CHIRPS || negative_phase >= PHYSICAL_CHIRPS ||
        positive_phase == negative_phase) {
        return false;
    }

    const unsigned tdm_phase = PHYSICAL_CHIRPS - positive_phase - negative_phase;
    for (unsigned loop = 0; loop < FP2_DSS_SLEEP_CAPON_LOOPS; ++loop) {
        Fp2DssIq16 *const positive = range + RECEIVERS * positive_phase;
        Fp2DssIq16 *const negative = range + RECEIVERS * negative_phase;
        Fp2DssIq16 *const tdm = range + RECEIVERS * tdm_phase;
        for (unsigned rx = 0; rx < RECEIVERS; ++rx) {
            const Fp2DssIq16 plus = positive[rx];
            const Fp2DssIq16 minus = negative[rx];
            const Fp2DssIq16 unmodulated = tdm[rx];
            positive[rx] = dss_sleep_capon_add_samples(plus, minus);
            negative[rx] = dss_sleep_capon_subtract_samples(plus, minus);
            tdm[rx] = dss_sleep_capon_add_samples(unmodulated, unmodulated);
        }
        range += FP2_RADAR_ANTENNAS;
    }
    return true;
}

void ref_fp2_dss_sleep_condition_capon_range(const Fp2DssIq16 input[FP2_DSS_SLEEP_CAPON_SAMPLES],
                                         Fp2DssIq16 output[FP2_DSS_SLEEP_CAPON_SAMPLES],
                                         Fp2DssComplexImRe mean[FP2_RADAR_ANTENNAS]) {
    const unsigned half = FP2_DSS_SLEEP_CAPON_LOOPS / 2;
    const float reciprocal = refined_reciprocal(FP2_DSS_SLEEP_CAPON_LOOPS);
    for (unsigned antenna = 0; antenna < FP2_RADAR_ANTENNAS; ++antenna) {
        int32_t sum_q = 0;
        int32_t sum_i = 0;
        for (unsigned loop = 0; loop < half; ++loop) {
            const Fp2DssIq16 first = input[loop * FP2_RADAR_ANTENNAS + antenna];
            const Fp2DssIq16 second = input[(loop + half) * FP2_RADAR_ANTENNAS + antenna];
            const Fp2DssIq16 pair = dss_sleep_capon_add_samples(first, second);
            sum_q += pair.imaginary;
            sum_i += pair.real;
        }
        mean[antenna] = (Fp2DssComplexImRe){(float)sum_q * reciprocal, (float)sum_i * reciprocal};
        // Each mean uses 24 saturated sums divided by 48, so its rounded
        // signed components fit in the two packed halfwords.
        const Fp2DssIq16 offset = {
            (int16_t)fp2_dss_nearest_integer(mean[antenna].imaginary),
            (int16_t)fp2_dss_nearest_integer(mean[antenna].real),
        };
        for (unsigned loop = 0; loop < FP2_DSS_SLEEP_CAPON_LOOPS; ++loop) {
            const Fp2DssIq16 sample = input[loop * FP2_RADAR_ANTENNAS + antenna];
            output[antenna * FP2_DSS_SLEEP_CAPON_LOOPS + loop] = dss_sleep_capon_subtract_samples(sample, offset);
        }
    }
}

bool ref_fp2_dss_sleep_capon_range(Fp2DssSleepCaponRange *workspace, Fp2DssIq16 *raw,
                               uint8_t positive_phase, uint8_t negative_phase,
                               const Fp2DssComplexImRe *azimuth, size_t range_stride,
                               float *heatmap_range, float *peak) {
    if (!ref_fp2_dss_sleep_decode_capon_bpm(raw, positive_phase, negative_phase)) {
        return false;
    }

    ref_fp2_dss_sleep_condition_capon_range(raw, workspace->samples, workspace->mean);
    for (unsigned sample = 0; sample < FP2_DSS_SLEEP_CAPON_SAMPLES; ++sample) {
        raw[sample] = workspace->samples[sample];
    }
    const uint8_t antennas = FP2_DSS_SLEEP_AZIMUTH_ANTENNAS;
    fp2_dss_estimate_covariance(workspace->samples, ref_fp2_dss_sleep_azimuth_order, NULL,
                               antennas, FP2_DSS_SLEEP_CAPON_LOOPS, workspace->matrix);
    fp2_dss_pack_covariance(workspace->matrix, antennas, 0.001f, workspace->inverse, workspace->packed);
    *peak = fp2_dss_four_antenna_spectrum(workspace->packed, azimuth, ref_fp2_dss_sleep_azimuth_order,
                                         FP2_DSS_SLEEP_AZIMUTH_BINS, true, range_stride, heatmap_range);
    return true;
}

/* dss_sleep_spectrum.c */
#include "dss_sleep_spectrum.h"

void ref_fp2_dss_sleep_spectrum_add(Fp2DssComplex *sum, const Fp2DssComplex *spectrum, size_t bins) {
    for (size_t bin = 0; bin < bins; ++bin) {
        sum[bin].real += spectrum[bin].real;
        sum[bin].imaginary += spectrum[bin].imaginary;
    }
}

void ref_fp2_dss_sleep_spectrum_power(const Fp2DssComplex *sum, float *power, size_t bins) {
    const float scale = 0x1p-9f;
    for (size_t bin = 0; bin < bins; ++bin) {
        const float real = sum[bin].real;
        const float imaginary = sum[bin].imaginary;
        power[bin] = (real * real + imaginary * imaginary) * scale;
    }
}

/* dss_sleep_cloud.c */
#include "dss_sleep_cloud.h"

#include "dss_doppler.h"

enum {
    FIRST_RANGE = 3,
    RANGE_LIMIT = FP2_RADAR_SLEEP_HEATMAP_RANGES - 4,
};

_Static_assert(FP2_DSS_SLEEP_AZIMUTH_BINS == (int)FP2_RADAR_SLEEP_HEATMAP_ANGLES, "Mode 9 angle grid");
_Static_assert(FP2_DSS_SLEEP_CFAR_RANGES == (int)FP2_RADAR_SLEEP_HEATMAP_RANGES, "Mode 9 range grid");

static uint32_t dss_sleep_cloud_dsp_cycles(void) {
#ifdef __TMS320C6X__
    uint32_t cycles;
    __asm__ volatile ("mvc .S2 TSCL,%0" : "=b"(cycles));
    return cycles;
#else
    return 0;
#endif
}

bool ref_fp2_dss_sleep_cloud_init(Fp2DssSleepCloud *state, const Fp2RadarPhaseCalibration *calibration) {
    state->frames = 0;
    for (unsigned range = 0; range < FP2_RADAR_SLEEP_HEATMAP_RANGES; ++range) {
        state->peak[range] = 0.0f;
    }
    ref_fp2_dss_sleep_capon_steering(calibration, state->azimuth, state->elevation);
    return fp2_dss_doppler_twiddles(FP2_DSS_SLEEP_DOPPLER_BINS, state->twiddles,
                                   FP2_DSS_SLEEP_DOPPLER_BINS) != 0;
}

void ref_fp2_dss_sleep_unwrap_range(Fp2DssIq16 *output, const Fp2DssIq16 *history, uint32_t frame_number) {
    const unsigned oldest = ((frame_number - 1) % FP2_DSS_SLEEP_FINE_HISTORY_FRAMES + 1) %
                            FP2_DSS_SLEEP_FINE_HISTORY_FRAMES;
    const unsigned offset = oldest * (FP2_DSS_SLEEP_CAPON_SAMPLES / FP2_DSS_SLEEP_FINE_HISTORY_FRAMES);
    const unsigned remaining = FP2_DSS_SLEEP_CAPON_SAMPLES - offset;
    for (unsigned i = 0; i < remaining; ++i) {
        output[i] = history[offset + i];
    }
    for (unsigned i = 0; i < offset; ++i) {
        output[remaining + i] = history[i];
    }
}

static bool dss_sleep_cloud_fine_inverse(Fp2DssSleepCloud *state, Fp2DssIq16 *row, unsigned range) {
    const uint32_t mask = UINT32_C(1) << (range % 32);
    uint32_t *ready = &state->inverse_ready[range / 32];
    if ((*ready & mask) == 0) {
        if (!fp2_dss_sleep_fine_inverse(&state->scratch.fine, row, state->inverse[range])) {
            return false;
        }
        *ready |= mask;
    }
    return true;
}

void ref_fp2_dss_sleep_cloud(Fp2DssSleepCloud *state, const Fp2DssSleepCloudProfile *profile,
                          Fp2DssSleepCube cube[2], Fp2RadarSleepHeatmapBuffer *heatmap,
                          Fp2RadarSleepPoints *points, Fp2RadarSleepBenchmarks *benchmarks) {
    const uint32_t frame_number = ++state->frames;
    const bool fine_active = frame_number >= FP2_DSS_SLEEP_FINE_HISTORY_FRAMES &&
                             frame_number % FP2_DSS_SLEEP_FINE_PERIOD == 0;
    fp2_dss_sleep_start_points(points);
    const uint32_t heatmap_started = dss_sleep_cloud_dsp_cycles();
    for (unsigned range = FIRST_RANGE; range < RANGE_LIMIT; ++range) {
        Fp2DssIq16 *row = cube[0][range];
        if (fine_active) {
            ref_fp2_dss_sleep_unwrap_range(row, cube[1][range], frame_number);
        }
        ref_fp2_dss_sleep_capon_range(&state->scratch.coarse, row, profile->positive_phase, profile->negative_phase,
                                 state->azimuth, FP2_RADAR_SLEEP_HEATMAP_RANGES,
                                 &heatmap->power[0][range], &state->peak[range]);
    }

    const uint32_t detector_started = dss_sleep_cloud_dsp_cycles();
    benchmarks->dynamic_heatmap_cycles = detector_started - heatmap_started;
    const size_t count = fp2_dss_sleep_cfar(&heatmap->power[0][0], state->peak, state->hits,
                                            FP2_DSS_SLEEP_CFAR_MAX_HITS);
    const uint32_t refinement_started = dss_sleep_cloud_dsp_cycles();
    benchmarks->dynamic_detection_cycles = refinement_started - detector_started;
    for (unsigned i = 0; i < sizeof(state->inverse_ready) / sizeof(*state->inverse_ready); ++i) {
        state->inverse_ready[i] = 0;
    }
    const Fp2DssSleepPointGrid grid = {
        .range_step = profile->range_step,
        .velocity_step = profile->velocity_step,
        .doppler_fft_size = FP2_DSS_SLEEP_DOPPLER_BINS,
        .stationary_only = fine_active,
        .stationary_bins = profile->stationary_bins,
    };
    for (size_t i = 0; i < count; ++i) {
        const Fp2DssCfarHit *hit = &state->hits[i];
        if ((float)hit->range * grid.range_step > FP2_DSS_SLEEP_POINT_MAX_METRES) {
            continue;
        }
        Fp2DssIq16 *row = cube[0][hit->range];
        if (!dss_sleep_cloud_fine_inverse(state, row, hit->range)) {
            continue;
        }
        Fp2DssDirection estimate;
        uint16_t bin;
        // Reuse the start of the published heatmap for the elevation spectrum.
        if (fp2_dss_sleep_fine_direction(&state->scratch.fine, row, state->inverse[hit->range], hit->angle,
                                         state->azimuth, state->elevation, state->twiddles, heatmap->power[0],
                                         &estimate, &bin)) {
            const Fp2DssSleepPointDirection direction = {
                .azimuth = estimate.azimuth, .elevation = estimate.elevation, .peak_power = estimate.peak,
                .doppler_bins = &bin,
            };
            fp2_dss_sleep_append_points(points, &grid, hit, &direction, 1, 1);
        }
    }
    benchmarks->dynamic_points = points->dynamic_count;
    benchmarks->dynamic_angle_doppler_cycles = dss_sleep_cloud_dsp_cycles() - refinement_started;
}
