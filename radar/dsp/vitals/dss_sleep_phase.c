#include "dss_sleep_phase.h"

#include "dss_math.h"

static float reduced_phase(float numerator, float denominator) {
    float estimate = reciprocal_estimate(denominator);
    estimate *= 2.0f - denominator * estimate;
    const float residual = 2.0f - denominator * estimate;
    const float ratio = (estimate * numerator) * residual;

    const float square = ratio * ratio;
    const float fourth = square * square;
    const float sixth = square * fourth;
    const float eighth = fourth * fourth;
    const float tenth = sixth * fourth;
    const float twelfth = eighth * fourth;
    const float low = (fourth * 0x1.996182p-3f + square * -0x1.555446p-2f) +
                      (eighth * 0x1.aef5eap-4f + sixth * -0x1.224e3ap-3f);
    const float high = (0x1.4286b8p-5f + (fourth * 0x1.2dac48p-9f + square * -0x1.c8f76ap-7f)) *
                       twelfth + tenth * -0x1.285f7ep-4f;
    return ratio + ratio * (low + high);
}

float fp2_dss_sleep_phase(float imaginary, float real, uint32_t *zero_pair) {
    const float half_turn = 0x1.921fb6p+1f;
    const float quarter_turn = 0x1.921fb6p+0f;
    if (real == 0.0f) {
        *zero_pair = imaginary == 0.0f;
        if (imaginary == 0.0f) {
            return 0.0f;
        }
        return imaginary < 0.0f ? -quarter_turn : quarter_turn;
    }
    if (imaginary == 0.0f) {
        return 0.0f;
    }
    if (fp2_dss_absolute(imaginary) > fp2_dss_absolute(real)) {
        return (imaginary < 0.0f ? -quarter_turn : quarter_turn) - reduced_phase(real, imaginary);
    }
    const float offset = real < 0.0f ? half_turn : 0.0f;
    return (imaginary < 0.0f ? -offset : offset) + reduced_phase(imaginary, real);
}

float fp2_dss_sleep_unwrap(float current, float previous, float *correction) {
    const double half_turn = 0x1.921fb54442c46p+1;
    const float difference = current - previous;
    float wraps = 0.0f;
    if ((double)difference > half_turn) {
        wraps = 1.0f;
    } else if ((double)difference < -half_turn) {
        wraps = -1.0f;
    }
    float wrapped = (float)((double)difference - (wraps + wraps) * half_turn);
    if (difference > 0.0f && (double)wrapped == -half_turn) {
        wrapped = 0x1.921fb6p+1f;
    }
    float adjustment = wrapped - difference;
    if ((adjustment < 0.0f && (double)adjustment > -half_turn) ||
        (adjustment > 0.0f && (double)adjustment < half_turn)) {
        adjustment = 0.0f;
    }
    *correction += adjustment;
    return current + *correction;
}
