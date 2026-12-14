#ifndef FP2_RADAR_DSS_STEERING_H
#define FP2_RADAR_DSS_STEERING_H

#include "dss_angle.h"

enum {
    FP2_DSS_AZIMUTH_BINS = 203,
    FP2_DSS_ELEVATION_BINS = 107,
};

extern const Fp2DssDirectionGrid fp2_dss_normal_grid;

// Generate angle-major steering rows containing antenna_count entries each.
// The grid uses finite direction cosines in [-1, 1]. Antenna positions are
// expressed in half wavelengths.
// A null phase array skips phase compensation. Keep the output disjoint
// from positions and phase.
void fp2_dss_generate_steering(float origin, float step, uint16_t bins,
                               const int8_t *positions, uint8_t antenna_count,
                               const Fp2DssComplexImRe *phase, Fp2DssComplexImRe *table);

// Generate the normal azimuth grid with antenna phase calibration.
void fp2_dss_normal_azimuth(const Fp2RadarAntennaConfig *config, Fp2DssComplexImRe *table);

// Multiply each azimuth row in place by the same 12-antenna elevation row.
void fp2_dss_rotate_steering(Fp2DssComplexImRe *azimuth,
                             const Fp2DssComplexImRe *elevation, uint16_t rows);

// Generate both normal-mode tables, with 12 consecutive entries per row.
void fp2_dss_normal_steering(const Fp2RadarAntennaConfig *config,
                            Fp2DssComplexImRe *azimuth, Fp2DssComplexImRe *elevation);

#endif
