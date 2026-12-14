#ifndef FP2_DSS_FALL_ANGLE_H
#define FP2_DSS_FALL_ANGLE_H

#include "dss_fall_twiddle.h"
#include "radar_array.h"

#include <stdbool.h>

enum { FP2_DSS_FALL_ANGLE_BINS = 172 };

typedef struct {
    int16_t cosine;
    int16_t sine;
} Fp2DssFallSteering;

Fp2DssFallQ31 fp2_dss_fall_angle_rotate(Fp2DssFallQ31 sample, Fp2DssFallSteering weight);

// Accumulate one antenna's calibrated Doppler value into a steering grid.
// The caller initializes the grid before the first antenna.
void fp2_dss_fall_angle_accumulate(Fp2DssFallQ31 spectrum[FP2_DSS_FALL_ANGLE_BINS],
                                   const Fp2DssFallSteering steering[FP2_DSS_FALL_ANGLE_BINS],
                                   const Fp2DssFallQ31 *sample);

// Accumulate all twelve antennas in the same integer arithmetic as twelve
// calls to angle_accumulate on a zeroed grid. Keep all buffers disjoint.
void fp2_dss_fall_angle_spectrum(Fp2DssFallQ31 *spectrum,
                                  const Fp2DssFallSteering weights[FP2_RADAR_ANTENNAS][FP2_DSS_FALL_ANGLE_BINS],
                                  const Fp2DssFallQ31 samples[FP2_RADAR_ANTENNAS]);

// Convert the grid to power and return the strongest bin and its power.
// The first maximum on each parity wins. A positive tie favors odd bins.
uint16_t fp2_dss_fall_angle_peak(const Fp2DssFallQ31 spectrum[FP2_DSS_FALL_ANGLE_BINS],
                                  float power[FP2_DSS_FALL_ANGLE_BINS], float *maximum);

// Convert a selected elevation bin and azimuth sine ratio to radians.
// The ratio comes from the two angle peaks and their trigonometric table.
// Returns false if the ratio is outside the physical interval.
bool fp2_dss_fall_angle_project(float azimuth_ratio, uint16_t elevation_bin,
                                float *azimuth, float *elevation);

// Convert the selected second angle peak's power to the point score.
float fp2_dss_fall_angle_score(float power);

#endif
