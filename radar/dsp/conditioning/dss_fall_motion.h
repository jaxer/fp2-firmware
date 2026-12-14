#ifndef FP2_DSS_FALL_MOTION_H
#define FP2_DSS_FALL_MOTION_H

#include "dss_fall_doppler.h"
#include "dss_fall_presence.h"

// Remove the rounded mean of the first 64 chirps of one range and antenna.
// Stride is measured in raw complex pairs. Write 64 interleaved pairs in the
// input lane order to the disjoint output buffer.
void fp2_dss_fall_motion_condition(const Fp2DssIq16 *chirps, size_t stride,
                                    int16_t output[2 * FP2_DSS_FALL_INPUT_WIDTH]);

// Remove the current 64-chirp mean and store [range][antenna][chirp].
bool fp2_dss_fall_motion_prepare(const Fp2DssRadarCube *cube,
                                 Fp2DssIq16 *conditioned, size_t capacity);

// Process one complete presence pass when the frame scheduler calls for it.
// The raw cube holds 80 range bins with at least 64 chirps per antenna.
// Supply initialized Doppler coefficients and keep all buffers disjoint.
bool fp2_dss_fall_motion_update(const Fp2DssRadarCube *cube,
                                 const Fp2DssFallDopplerCoefficients *coefficients,
                                 Fp2DssFallDopplerScratch *scratch,
                                 Fp2DssFallPresence *presence);

#endif
