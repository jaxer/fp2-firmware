#ifndef FP2_RADAR_MSS_SLEEP_CLOUD_H
#define FP2_RADAR_MSS_SLEEP_CLOUD_H

#include "mss_sleep_tracking.h"

// The mode 9 ARM receiver applies the configured pitch, compacts the accepted
// polar points up to the first point beyond 5 m, and converts Q3 SNR to the
// tracker's signed integer format.
// Each output array has room for point_count entries and may alias its input.
// The receiver does not write the output noise halfword.
size_t fp2_mss_sleep_prepare_cloud(const Fp2MssSleepBed *bed, float pitch_radians,
                                   const Fp2MssSleepPolarPoint *points,
                                   const Fp2MssSleepPointQuality *quality, size_t point_count,
                                   Fp2MssSleepPolarPoint *filtered,
                                   Fp2MssSleepPointQuality *filtered_quality,
                                   float *mean_velocity);

#endif
