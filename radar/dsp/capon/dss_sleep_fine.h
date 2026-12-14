#ifndef FP2_DSS_SLEEP_FINE_H
#define FP2_DSS_SLEEP_FINE_H

#include "dss_sleep_capon.h"

enum {
    FP2_DSS_SLEEP_FINE_PACKED = FP2_RADAR_ANTENNAS * (FP2_RADAR_ANTENNAS + 1) / 2,
    FP2_DSS_SLEEP_DOPPLER_BINS = 128,
};

typedef union {
    struct {
        Fp2DssComplexImRe matrix[FP2_RADAR_ANTENNAS * FP2_RADAR_ANTENNAS];
        Fp2DssComplexImRe inverse[FP2_RADAR_ANTENNAS * FP2_RADAR_ANTENNAS];
    } covariance;
    struct {
        Fp2DssComplex chirps[FP2_DSS_SLEEP_DOPPLER_BINS];
        Fp2DssComplex spectrum[FP2_DSS_SLEEP_DOPPLER_BINS];
        float power[FP2_DSS_SLEEP_DOPPLER_BINS];
    } doppler;
} Fp2DssSleepFineWorkspace;

// Invert one conditioned range using all 12 antennas and the fine-search
// diagonal load. The caller may reuse this packed result for later hits
// at the same range in this frame. Keep packed and workspace disjoint.
bool fp2_dss_sleep_fine_inverse(
    Fp2DssSleepFineWorkspace *workspace,
    const Fp2DssIq16 samples[FP2_DSS_SLEEP_CAPON_SAMPLES],
    Fp2DssComplexImRe packed[FP2_DSS_SLEEP_FINE_PACKED]);

// Estimate the elevation and Doppler of one coarse hit. The steering
// arrays contain all mode 9 azimuth/elevation rows. The caller supplies
// native Doppler twiddles generated once by fp2_dss_doppler_twiddles and
// the elevation spectrum workspace, which may alias the published heatmap.
bool fp2_dss_sleep_fine_direction(
    Fp2DssSleepFineWorkspace *workspace,
    const Fp2DssIq16 samples[FP2_DSS_SLEEP_CAPON_SAMPLES],
    const Fp2DssComplexImRe packed[FP2_DSS_SLEEP_FINE_PACKED], uint16_t coarse_angle,
    const Fp2DssComplexImRe *azimuth, const Fp2DssComplexImRe *elevation,
    const Fp2DssComplex *twiddles, float elevation_power[FP2_DSS_SLEEP_ELEVATION_BINS],
    Fp2DssDirection *direction, uint16_t *doppler_bin);

#endif
