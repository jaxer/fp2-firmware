#include "dss_fall_network.h"

#include "dss_fall_conv.h"
#include "dss_fall_tensor.h"
#include <stdint.h>  // TI C99 static-assert compatibility.

_Static_assert(sizeof(Fp2DssFallModel) == FP2_DSS_FALL_MODEL_BYTES, "Unexpected fall model size");
_Static_assert(offsetof(Fp2DssFallModel, conv2) == 624, "Unexpected conv2 offsets");
_Static_assert(offsetof(Fp2DssFallModel, conv3) == 3040, "Unexpected conv3 offsets");
_Static_assert(offsetof(Fp2DssFallModel, dense1) == 4080, "Unexpected dense1 offsets");
_Static_assert(offsetof(Fp2DssFallModel, dense2) == 26640, "Unexpected dense2 offsets");

void fp2_dss_fall_dense_relu(float *output, const float *input, size_t inputs, size_t outputs,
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

void fp2_dss_fall_infer(Fp2DssFallNetworkWorkspace *workspace, const Fp2DssFallModel *model,
                        float input[FP2_DSS_FALL_INPUT_FLOATS], float output[2]) {
    float *convolution = workspace->convolution;
    float *pooled = workspace->pooled;

    fp2_dss_fall_normalize(input, FP2_DSS_FALL_INPUT_FLOATS);
    fp2_dss_fall_conv(convolution, input, 64, 80, 1, 5, 6, model->conv1, model->bias1);
    fp2_dss_fall_pool2x2(convolution, 60, 76, 6, pooled);
    fp2_dss_fall_conv(convolution, pooled, 30, 38, 6, 5, 4, model->conv2, model->bias2);
    fp2_dss_fall_pool2x2(convolution, 26, 34, 4, pooled);
    fp2_dss_fall_conv(convolution, pooled, 13, 17, 4, 4, 4, model->conv3, model->bias3);
    fp2_dss_fall_pool2x2(convolution, 10, 14, 4, pooled);
    fp2_dss_fall_dense_relu(convolution, pooled, 140, 40, model->dense1, model->bias4);
    fp2_dss_fall_dense_relu(output, convolution, 40, 2, model->dense2, model->bias5);
}
