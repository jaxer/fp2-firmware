#ifndef FP2_DSS_FALL_PRESENCE_H
#define FP2_DSS_FALL_PRESENCE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "dss_fall_profile.h"

enum { FP2_DSS_FALL_PRESENCE_FRAMES = 20 };

typedef struct {
    float history[FP2_DSS_FALL_PRESENCE_FRAMES][FP2_RADAR_FALL_PRESENCE_BINS];
    float bins[FP2_RADAR_FALL_PRESENCE_BINS];
    float level;
    uint8_t frames;
    bool ready;
} Fp2DssFallPresence;

// Zero the state at startup. Begin each DSP presence pass before feeding the
// 80 range bins in ascending order. Each bin supplies powers across Doppler.
// The final bin advances warmup or publishes the new spectrum and total level.
void fp2_dss_fall_presence_begin(Fp2DssFallPresence *state);
void fp2_dss_fall_presence_bin(Fp2DssFallPresence *state, size_t bin,
                               const float *power, size_t doppler_bins);

#endif
