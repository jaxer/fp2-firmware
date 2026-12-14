#include "dss_fall_presence.h"

#ifndef __TMS320C6X__
#include <math.h>
#endif

static float divide_to_single(float numerator, float denominator) {
    // Keep the C674x compiler from narrowing the division to its short
    // single-precision reciprocal sequence before the final rounding.
    const volatile double quotient = (double)numerator / (double)denominator;
    return (float)quotient;
}

static float variation(const float samples[FP2_DSS_FALL_PRESENCE_FRAMES]) {
    float sum = 0.0f;
    for (size_t i = 0; i < FP2_DSS_FALL_PRESENCE_FRAMES; ++i) {
        sum += samples[i];
    }
    const float mean = divide_to_single(sum, FP2_DSS_FALL_PRESENCE_FRAMES);
    if (mean == 0.0f) {
        // The TI DSP division routine returns this word for a silent bin.
        const union { uint32_t bits; float value; } nan = {.bits = UINT32_C(0x7fffffff)};
        return nan.value;
    }
    float squared_deviations = 0.0f;
    for (size_t i = 0; i < FP2_DSS_FALL_PRESENCE_FRAMES; ++i) {
        const float delta = samples[i] - mean;
        squared_deviations += delta * delta;
    }
    const double variance = divide_to_single(squared_deviations, FP2_DSS_FALL_PRESENCE_FRAMES - 1);
#ifdef __TMS320C6X__
    double root = 0.0;
    if (variance > 0.0) {
        double estimate;
#if defined(__TI_COMPILER_VERSION__)
        estimate = _rsqrdp(variance);
#else
        __asm__("rsqrdp .S1 %P1:%p1,%P0:%p0" : "=a"(estimate) : "a"(variance));
#endif
        for (size_t i = 0; i < 3; ++i) {
            const double correction = 0.5 - ((variance * estimate) * 0.5) * estimate;
            estimate += estimate * correction;
        }
        const double product = variance * estimate;
        root = product + product * (0.5 - (product * 0.5) * estimate);
    }
#else
    const double root = sqrt(variance);
#endif
    return 100.0f * divide_to_single((float)root, mean);
}

void fp2_dss_fall_presence_begin(Fp2DssFallPresence *state) {
    for (size_t i = 1; i < FP2_DSS_FALL_PRESENCE_FRAMES; ++i) {
        for (size_t bin = 0; bin < FP2_RADAR_FALL_PRESENCE_BINS; ++bin) {
            state->history[i - 1][bin] = state->history[i][bin];
        }
    }
}

void fp2_dss_fall_presence_bin(Fp2DssFallPresence *state, size_t bin,
                               const float *power, size_t doppler_bins) {
    float energy = 0.0f;
    for (size_t i = 0; i < doppler_bins; ++i) {
        energy += power[i];
    }
    state->history[FP2_DSS_FALL_PRESENCE_FRAMES - 1][bin] = energy;
    if (bin != FP2_RADAR_FALL_PRESENCE_BINS - 1) {
        return;
    }
    if (state->frames < FP2_DSS_FALL_PRESENCE_FRAMES) {
        ++state->frames;
        return;
    }

    state->ready = true;
    float samples[FP2_DSS_FALL_PRESENCE_FRAMES];
    for (size_t range_bin = 0; range_bin < FP2_RADAR_FALL_PRESENCE_BINS; ++range_bin) {
        for (size_t i = 0; i < FP2_DSS_FALL_PRESENCE_FRAMES; ++i) {
            samples[i] = state->history[i][range_bin];
        }
        state->bins[range_bin] = variation(samples);
    }
    for (size_t i = 0; i < FP2_DSS_FALL_PRESENCE_FRAMES; ++i) {
        float total = 0.0f;
        for (size_t range_bin = 0; range_bin < FP2_RADAR_FALL_PRESENCE_BINS; ++range_bin) {
            total += state->history[i][range_bin];
        }
        samples[i] = total;
    }
    state->level = variation(samples);
}
