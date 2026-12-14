#include "dss_fall_score.h"

float fp2_dss_fall_score_push(Fp2DssFallScore *state, const float output[2]) {
    const float first = output[0];
    const float second = output[1];
    float first_sum = first;
    float second_sum = second;
    for (unsigned i = 1; i < FP2_DSS_FALL_SCORE_FRAMES; ++i) {
        const float previous_first = state->output[i][0];
        const float previous_second = state->output[i][1];
        state->output[i - 1][0] = previous_first;
        state->output[i - 1][1] = previous_second;
        first_sum += previous_first;
        second_sum += previous_second;
    }
    state->output[FP2_DSS_FALL_SCORE_FRAMES - 1][0] = first;
    state->output[FP2_DSS_FALL_SCORE_FRAMES - 1][1] = second;
    return second_sum - first_sum;
}
