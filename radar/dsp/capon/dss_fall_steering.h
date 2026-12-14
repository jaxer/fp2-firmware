#ifndef FP2_DSS_FALL_STEERING_H
#define FP2_DSS_FALL_STEERING_H

#include "dss_fall_angle.h"
#include "radar_array.h"

typedef struct {
    Fp2DssFallSteering azimuth[FP2_RADAR_ANTENNAS][FP2_DSS_FALL_ANGLE_BINS];
    Fp2DssFallSteering elevation[FP2_RADAR_ANTENNAS][FP2_DSS_FALL_ANGLE_BINS];
    Fp2RadarComplexImRe direction[FP2_DSS_FALL_ANGLE_BINS];
    Fp2DssFallQ31 calibration[FP2_RADAR_ANTENNAS];
} Fp2DssFallSteeringTables;

// Generate the point detector's antenna-major steering tables and float
// sine/cosine pairs for the fall-mode waveform, at integer degrees -86 through 85.
// The calibration pairs use the configured finite phase coefficients.
void fp2_dss_fall_steering(const Fp2RadarAntennaConfig *antenna,
                           Fp2DssFallSteeringTables *tables);

#endif
