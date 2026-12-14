#ifndef FP2_DSS_SLEEP_POINTS_H
#define FP2_DSS_SLEEP_POINTS_H

#include "dss_cfar.h"
#include "radar_sleep_points.h"

enum { FP2_DSS_SLEEP_POINT_MAX_METRES = 5 };

typedef struct {
    float range_step;
    float velocity_step;
    uint16_t doppler_fft_size;
    // Drop velocities outside +/- stationary_bins and zero the accepted ones.
    bool stationary_only;
    uint16_t stationary_bins;
} Fp2DssSleepPointGrid;

typedef struct {
    float azimuth;
    float elevation;
    float peak_power;
    const uint16_t *doppler_bins;
} Fp2DssSleepPointDirection;

// Start a mode 9 dynamic point record. The point arrays retain their contents.
void fp2_dss_sleep_start_points(Fp2RadarSleepPoints *record);

// Append the ordered fine directions and Doppler bins for one coarse hit.
// Each direction has bins_per_direction bins. Updates the total and dynamic counts.
size_t fp2_dss_sleep_append_points(Fp2RadarSleepPoints *record, const Fp2DssSleepPointGrid *grid,
                                   const Fp2DssCfarHit *hit,
                                   const Fp2DssSleepPointDirection *directions,
                                   size_t direction_count, size_t bins_per_direction);

#endif
