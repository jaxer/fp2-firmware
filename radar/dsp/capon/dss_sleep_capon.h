#ifndef FP2_DSS_SLEEP_CAPON_H
#define FP2_DSS_SLEEP_CAPON_H

#include "dss_steering.h"

enum {
    FP2_DSS_SLEEP_CAPON_LOOPS = 48,
    FP2_DSS_SLEEP_CAPON_SAMPLES = FP2_RADAR_ANTENNAS * FP2_DSS_SLEEP_CAPON_LOOPS,
    FP2_DSS_SLEEP_AZIMUTH_BINS = 187,
    FP2_DSS_SLEEP_ELEVATION_BINS = 27,
    FP2_DSS_SLEEP_AZIMUTH_ANTENNAS = 4,
};

extern const Fp2DssDirectionGrid fp2_dss_sleep_capon_grid;
extern const uint8_t fp2_dss_sleep_azimuth_order[FP2_DSS_SLEEP_AZIMUTH_ANTENNAS];

void fp2_dss_sleep_capon_steering(const Fp2RadarPhaseCalibration *calibration,
                                  Fp2DssComplexImRe *azimuth, Fp2DssComplexImRe *elevation);

// Decode the two BPM phases and double the TDM chirp in place. The IQ
// layout has 48 slow-time groups of three physical chirps and four RX.
// The two phase indices identify distinct chirps within each group.
bool fp2_dss_sleep_decode_capon_bpm(Fp2DssIq16 range[FP2_DSS_SLEEP_CAPON_SAMPLES],
                                    uint8_t positive_phase, uint8_t negative_phase);

// For one range, subtract the slow-time mean and transpose to contiguous
// samples per virtual antenna. Keep all three buffers disjoint.
void fp2_dss_sleep_condition_capon_range(const Fp2DssIq16 input[FP2_DSS_SLEEP_CAPON_SAMPLES],
                                         Fp2DssIq16 output[FP2_DSS_SLEEP_CAPON_SAMPLES],
                                         Fp2DssComplexImRe mean[FP2_RADAR_ANTENNAS]);

typedef struct {
    Fp2DssIq16 samples[FP2_DSS_SLEEP_CAPON_SAMPLES];
    Fp2DssComplexImRe mean[FP2_RADAR_ANTENNAS];
    Fp2DssComplexImRe matrix[FP2_DSS_SLEEP_AZIMUTH_ANTENNAS * FP2_DSS_SLEEP_AZIMUTH_ANTENNAS];
    Fp2DssComplexImRe inverse[FP2_DSS_SLEEP_AZIMUTH_ANTENNAS * FP2_DSS_SLEEP_AZIMUTH_ANTENNAS];
    Fp2DssComplexImRe packed[10];
} Fp2DssSleepCaponRange;

// Take the raw chirps for one range and write its values in the angle-major
// heatmap. The caller passes the column address and range stride. This also
// replaces the raw row with the conditioned samples for fine angle and Doppler
// processing. Gather vital-sign samples before calling it.
bool fp2_dss_sleep_capon_range(Fp2DssSleepCaponRange *workspace, Fp2DssIq16 *raw,
                               uint8_t positive_phase, uint8_t negative_phase,
                               const Fp2DssComplexImRe *azimuth, size_t range_stride,
                               float *heatmap_range, float *peak);

#endif
