#ifndef FP2_DSS_FALL_CONV_H
#define FP2_DSS_FALL_CONV_H

#include <stddef.h>

// Valid, unit-stride convolution followed by ReLU. Input and output contain
// contiguous row-major channel planes. Coefficients are ordered by output
// channel, input channel, kernel row, and kernel column. The caller provides
// disjoint arrays and a nonzero kernel no larger than either input dimension.
void fp2_dss_fall_conv(float *output, const float *input, size_t width, size_t height,
                       size_t input_channels, size_t kernel, size_t output_channels,
                       const float *weights, const float *biases);

#endif
