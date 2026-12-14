#include "dss_fall_tensor.h"

#include <float.h>

void fp2_dss_fall_pool2x2(const float *restrict input, size_t width, size_t height,
                         size_t channels, float *restrict output) {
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

void fp2_dss_fall_normalize(float *input, size_t count) {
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
    // rounding to the single-precision scale.
    const volatile double reciprocal =
        span == 0.0f ? __builtin_inf() : span > FLT_MAX ? 0.0 : 1.0 / (double)span;
    const float scale = (float)reciprocal;
    for (size_t index = 0; index < count; ++index) {
        input[index] = (input[index] - minimum) * scale;
    }
}
