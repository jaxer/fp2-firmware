#ifndef FP2_DSS_FALL_TENSOR_H
#define FP2_DSS_FALL_TENSOR_H

#include <stddef.h>

// Each channel occupies a contiguous height-by-width plane. Pooling
// uses non-overlapping 2-by-2 windows and discards incomplete edges.
// The output has room for (width / 2) * (height / 2) * channels
// values and occupies separate storage from input.
void fp2_dss_fall_pool2x2(const float *input, size_t width, size_t height,
                         size_t channels, float *output);

// Normalize the complete input tensor in place. The running minimum and
// maximum start at FLT_MAX and FLT_MIN, respectively.
void fp2_dss_fall_normalize(float *input, size_t count);

#endif
