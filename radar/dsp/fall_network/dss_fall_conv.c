#include "dss_fall_conv.h"
#include <stdint.h>

// The model has 25, 150 and 64 taps. Predecode patch offsets once per
// convolution rather than paying a prolog/epilog for each four/five-tap row.
static void flat_convolution(float *restrict output, const float *restrict input,
                               const float *restrict weights, const uint16_t *restrict offsets,
                               float bias, size_t taps, size_t width, size_t columns, size_t rows) {
    for (size_t y = 0; y < rows; ++y) {
        for (size_t x = 0; x < columns; ++x) {
            const float *restrict patch = input + y * width + x;
            float sum = bias;
#if defined(__TI_COMPILER_VERSION__)
#pragma MUST_ITERATE(16, 150, 1)
#pragma UNROLL(1)
#endif
            for (size_t tap = 0; tap < taps; ++tap) {
                sum += patch[offsets[tap]] * weights[tap];
            }
            *output++ = sum > 0.0f ? sum : 0.0f;
        }
    }
}

void fp2_dss_fall_conv(float *restrict output, const float *restrict input, size_t width, size_t height,
                       size_t input_channels, size_t kernel, size_t output_channels,
                       const float *restrict weights, const float *restrict biases) {
    const size_t output_width = width - kernel + 1;
    const size_t output_height = height - kernel + 1;
    const size_t input_plane = width * height;
    const size_t taps = input_channels * kernel * kernel;

    if (taps >= 16 && taps <= 150 && input_channels * input_plane <= UINT16_MAX) {
        uint16_t offsets[150];
        size_t tap = 0;
        for (size_t channel = 0; channel < input_channels; ++channel) {
            for (size_t ky = 0; ky < kernel; ++ky) {
                for (size_t kx = 0; kx < kernel; ++kx) {
                    offsets[tap++] = (uint16_t)(channel * input_plane + ky * width + kx);
                }
            }
        }
        for (size_t filter = 0; filter < output_channels; ++filter) {
            flat_convolution(output + filter * output_width * output_height, input,
                             weights + filter * taps, offsets, biases[filter], taps, width,
                             output_width, output_height);
        }
        return;
    }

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
