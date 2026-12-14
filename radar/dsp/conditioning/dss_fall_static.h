#ifndef FP2_DSS_FALL_STATIC_H
#define FP2_DSS_FALL_STATIC_H

#include "dss_cube.h"
#include "dss_fall_network.h"

enum {
    FP2_DSS_FALL_STATIC_FRAMES = 32,
    FP2_DSS_FALL_STATIC_CELLS = FP2_DSS_FALL_INPUT_HEIGHT * FP2_RADAR_ANTENNAS,
    FP2_DSS_FALL_STATIC_SAMPLES = FP2_DSS_FALL_STATIC_CELLS * FP2_DSS_ACTIVE_LOOPS,
};

typedef struct {
    Fp2DssIq16 planes[FP2_DSS_FALL_STATIC_FRAMES][FP2_DSS_FALL_STATIC_CELLS];
    uint8_t oldest;
} Fp2DssFallStaticHistory;

// Clear the 32 frame averages before starting acquisition.
void fp2_dss_fall_static_reset(Fp2DssFallStaticHistory *history);

// From the 80-range, 12-antenna raw cube, remove the average of the prior
// 32 frames from the first 64 chirps. Store the result as [range][antenna][chirp]
// in raw lane order and advance the history with the current raw averages.
// Capacity is in complex pairs. Keep all three buffers disjoint.
bool fp2_dss_fall_static_prepare(const Fp2DssRadarCube *cube,
                                 Fp2DssFallStaticHistory *history,
                                 Fp2DssIq16 *conditioned, size_t capacity);

#endif
