#ifndef FP2_DSS_FALL_NETWORK_H
#define FP2_DSS_FALL_NETWORK_H

#include <stddef.h>

enum {
    FP2_DSS_FALL_INPUT_WIDTH = 64,
    FP2_DSS_FALL_INPUT_HEIGHT = 80,
    FP2_DSS_FALL_INPUT_FLOATS = FP2_DSS_FALL_INPUT_WIDTH * FP2_DSS_FALL_INPUT_HEIGHT,
    FP2_DSS_FALL_MODEL_BYTES = 26968,
};

// Binary32 values in the order stored in the mode 8 model record.
typedef struct {
    float conv1[6 * 5 * 5];
    float bias1[6];
    float conv2[4 * 6 * 5 * 5];
    float bias2[4];
    float conv3[4 * 4 * 4 * 4];
    float bias3[4];
    float dense1[40 * 140];
    float bias4[40];
    float dense2[2 * 40];
    float bias5[2];
} Fp2DssFallModel;

typedef struct {
    float convolution[60 * 76 * 6];
    float pooled[30 * 38 * 6];
} Fp2DssFallNetworkWorkspace;

void fp2_dss_fall_dense_relu(float *output, const float *input, size_t inputs, size_t outputs,
                             const float *weights, const float *biases);

// Normalize the range/Doppler tensor in place and run the fall-mode network.
// The Doppler cells of each range row are contiguous. Model, input, workspace
// and output use disjoint storage.
void fp2_dss_fall_infer(Fp2DssFallNetworkWorkspace *workspace, const Fp2DssFallModel *model,
                        float input[FP2_DSS_FALL_INPUT_FLOATS], float output[2]);

#endif
