#ifndef FP2_DSS_FALL_POINTS_H
#include "radar_points.h"
#define FP2_DSS_FALL_POINTS_H

#include "dss_fall_doppler.h"
#include "dss_fall_presence.h"
#include "dss_fall_steering.h"

typedef struct {
    int32_t magnitude[FP2_DSS_FALL_INPUT_FLOATS];
    uint32_t integral[FP2_DSS_FALL_INPUT_FLOATS];
    uint8_t mask[FP2_DSS_FALL_INPUT_FLOATS];
} Fp2DssFallDetectionGrid;

typedef struct {
    Fp2DssFallDopplerScratch doppler;
    Fp2DssFallQ31 spectrum[FP2_RADAR_ANTENNAS][FP2_DSS_FALL_INPUT_WIDTH];
    Fp2DssFallQ31 angles[FP2_DSS_FALL_ANGLE_BINS];
    float angle_power[FP2_DSS_FALL_ANGLE_BINS];
} Fp2DssFallPointScratch;

// The application bounds expensive refinements across both passes. Zero means
// unlimited.
#ifndef FP2_DSS_FALL_REFINEMENT_CAP
#define FP2_DSS_FALL_REFINEMENT_CAP 1024
#endif

// Detect range/Doppler candidates from a conditioned [range][antenna][chirp]
// cube. A static pass also advances the motion-presence history.
bool fp2_dss_fall_detect(const Fp2DssIq16 *conditioned,
                          const Fp2DssFallDopplerCoefficients *coefficients,
                          Fp2DssFallDetectionGrid *grid, Fp2DssFallDopplerScratch *scratch,
                          Fp2DssFallPresence *presence);

// Refine each selected cell into a polar point and return its count.
// The caller passes the remaining capacity of the shared point bank.
size_t fp2_dss_fall_points(const Fp2DssIq16 *conditioned,
                            const Fp2DssFallDopplerCoefficients *coefficients,
                            const Fp2DssFallDetectionGrid *grid, const Fp2DssFallSteeringTables *steering,
                            Fp2DssFallPointScratch *scratch, Fp2RadarPoint *points, size_t capacity);

// Same ordered output prefix as fp2_dss_fall_points, limited by a caller-owned
// refinement count shared across dynamic/static passes. NULL means unlimited.
// A zero balance does no transforms or point writes. FFT failure does not consume
// a refinement; rejected projections do. Exhaustion is explicit, never a new hit.
size_t fp2_dss_fall_points_bounded(const Fp2DssIq16 *conditioned,
                            const Fp2DssFallDopplerCoefficients *coefficients,
                            const Fp2DssFallDetectionGrid *grid, const Fp2DssFallSteeringTables *steering,
                            Fp2DssFallPointScratch *scratch, Fp2RadarPoint *points, size_t capacity,
                            size_t *remaining);

#endif
