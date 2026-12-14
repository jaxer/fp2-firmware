#include "dss_sleep_fine.h"

bool fp2_dss_sleep_fine_inverse(
    Fp2DssSleepFineWorkspace *workspace,
    const Fp2DssIq16 samples[FP2_DSS_SLEEP_CAPON_SAMPLES],
    Fp2DssComplexImRe packed[FP2_DSS_SLEEP_FINE_PACKED]) {
    static const uint8_t order[FP2_RADAR_ANTENNAS] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11};
    return fp2_dss_estimate_covariance(samples, order, NULL, FP2_RADAR_ANTENNAS,
                                       FP2_DSS_SLEEP_CAPON_LOOPS, workspace->covariance.matrix) &&
           fp2_dss_pack_covariance(workspace->covariance.matrix, FP2_RADAR_ANTENNAS,
                                  0.03f, workspace->covariance.inverse, packed);
}

bool fp2_dss_sleep_fine_direction(
    Fp2DssSleepFineWorkspace *workspace,
    const Fp2DssIq16 samples[FP2_DSS_SLEEP_CAPON_SAMPLES],
    const Fp2DssComplexImRe packed[FP2_DSS_SLEEP_FINE_PACKED], uint16_t coarse_angle,
    const Fp2DssComplexImRe *azimuth, const Fp2DssComplexImRe *elevation,
    const Fp2DssComplex *twiddles, float elevation_power[FP2_DSS_SLEEP_ELEVATION_BINS],
    Fp2DssDirection *direction, uint16_t *doppler_bin) {
    Fp2DssAntennaWeight weights[FP2_RADAR_ANTENNAS];
    if (coarse_angle >= FP2_DSS_SLEEP_AZIMUTH_BINS ||
        !fp2_dss_estimate_sleep_direction(&fp2_dss_sleep_capon_grid, coarse_angle, packed,
                                          azimuth + (size_t)coarse_angle * FP2_RADAR_ANTENNAS, elevation,
                                          FP2_DSS_SLEEP_ELEVATION_BINS, elevation_power, weights,
                                          direction)) {
        return false;
    }

    Fp2DssComplex *chirps = workspace->doppler.chirps;
    if (!fp2_dss_beamform_chirps(samples, weights, FP2_RADAR_ANTENNAS,
                                 FP2_DSS_SLEEP_CAPON_LOOPS, chirps)) {
        return false;
    }
    for (unsigned chirp = FP2_DSS_SLEEP_CAPON_LOOPS; chirp < FP2_DSS_SLEEP_DOPPLER_BINS; ++chirp) {
        chirps[chirp] = (Fp2DssComplex){0};
    }
    if (!fp2_dss_doppler_fft(chirps, FP2_DSS_SLEEP_DOPPLER_BINS, twiddles, workspace->doppler.spectrum)) {
        return false;
    }
    *doppler_bin = fp2_dss_doppler_power(workspace->doppler.spectrum, FP2_DSS_SLEEP_DOPPLER_BINS,
                                        workspace->doppler.power);
    return true;
}
