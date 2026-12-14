#ifndef FP2_DSS_SLEEP_CLOUD_H
#define FP2_DSS_SLEEP_CLOUD_H

#include "dss_sleep_fine.h"
#include "dss_sleep_points.h"
#include "radar_sleep_result_buffers.h"

enum {
    FP2_DSS_SLEEP_FINE_HISTORY_FRAMES = 24,
    FP2_DSS_SLEEP_FINE_PERIOD = 10,
    // Admission bounds, not WCET: one atomic row/attempt can cross a cutoff.
    // Reserve the remaining post-burst time for that unit and publication.
    FP2_DSS_SLEEP_CFAR_STOP_CYCLES = 33000000,
    FP2_DSS_SLEEP_REFINE_STOP_CYCLES = 34500000,
};

typedef Fp2DssIq16 Fp2DssSleepCube[FP2_RADAR_SLEEP_HEATMAP_RANGES][FP2_DSS_SLEEP_CAPON_SAMPLES];

typedef struct {
    float range_step;
    float velocity_step;
    uint16_t stationary_bins;
    uint8_t positive_phase;
    uint8_t negative_phase;
} Fp2DssSleepCloudProfile;

typedef struct {
    Fp2DssComplexImRe azimuth[FP2_DSS_SLEEP_AZIMUTH_BINS * FP2_RADAR_ANTENNAS];
    Fp2DssComplexImRe elevation[FP2_DSS_SLEEP_ELEVATION_BINS * FP2_RADAR_ANTENNAS];
    Fp2DssComplex twiddles[FP2_DSS_SLEEP_DOPPLER_BINS];
    Fp2DssComplexImRe inverse[FP2_RADAR_SLEEP_HEATMAP_RANGES][FP2_DSS_SLEEP_FINE_PACKED];
    uint32_t inverse_ready[FP2_RADAR_SLEEP_HEATMAP_RANGES / 32];
    Fp2DssCfarHit hits[FP2_DSS_SLEEP_CFAR_MAX_HITS];
    float peak[FP2_RADAR_SLEEP_HEATMAP_RANGES];
    union {
        Fp2DssSleepCaponRange coarse;
        Fp2DssSleepFineWorkspace fine;
    } scratch;
    uint32_t frames;
} Fp2DssSleepCloud;

bool fp2_dss_sleep_cloud_init(Fp2DssSleepCloud *state, const Fp2RadarPhaseCalibration *calibration);

// Reorder a range of the fine-motion ring into its chronological slow-time order.
void fp2_dss_sleep_unwrap_range(Fp2DssIq16 *output, const Fp2DssIq16 *history, uint32_t frame_number);

// Call after the vital-sign gather. Each processed range is replaced by the
// conditioned IQ for fine direction and Doppler. The second cube is the raw
// slow-time ring written by acquisition. Keep it separate from the first.
void fp2_dss_sleep_cloud(Fp2DssSleepCloud *state, const Fp2DssSleepCloudProfile *profile,
                          Fp2DssSleepCube cube[2], Fp2RadarSleepHeatmapBuffer *heatmap,
                          Fp2RadarSleepPoints *points, Fp2RadarSleepBenchmarks *benchmarks);

#endif
