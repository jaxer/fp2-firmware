#include "mss_sleep_cloud.h"

#include <math.h>

#include "radar.h"

size_t fp2_mss_sleep_prepare_cloud(const Fp2MssSleepBed *bed, float pitch_radians,
                                   const Fp2MssSleepPolarPoint *points,
                                   const Fp2MssSleepPointQuality *quality, size_t point_count,
                                   Fp2MssSleepPolarPoint *filtered,
                                   Fp2MssSleepPointQuality *filtered_quality,
                                   float *mean_velocity) {
    const bool reverse_elevation = fp2_mss_sleep_reverse_bed_x(bed);
    const double velocity_limit = 2.15;
    size_t kept = 0;
    size_t velocity_count = 0;
    float velocity_sum = 0.0f;
    for (size_t i = 0; i < point_count; ++i) {
        Fp2MssSleepPolarPoint point = points[i];
        if (point.range > 5.0f) {
            break;
        }
        point.elevation = reverse_elevation ? -(pitch_radians + point.elevation)
                                             : point.elevation - pitch_radians;
        const Fp2RadarPoint polar = {.range = point.range, .azimuth = point.azimuth,
                                    .elevation = point.elevation, .radial_velocity = point.radial_velocity};
        Fp2RadarCartesianPoint cartesian;
        fp2_radar_project_point(&polar, false, INFINITY, 0, &cartesian);
        if (!(cartesian.x >= -2.5f && cartesian.x <= 2.5f && cartesian.y > 0.0f && cartesian.y <= 3.0f)) {
            continue;
        }
        filtered[kept] = point;
        filtered_quality[kept].snr = quality[i].snr / 8;
        ++kept;
        const double velocity = point.radial_velocity;
        if (velocity >= -velocity_limit && velocity <= velocity_limit && velocity != 0.0) {
            velocity_sum += point.radial_velocity;
            ++velocity_count;
        }
    }

    const float mean = velocity_count == 0 ? 0.0f : velocity_sum / (float)velocity_count;
    for (size_t i = 0; i < kept; ++i) {
        const double velocity = filtered[i].radial_velocity;
        if (velocity > velocity_limit || velocity < -velocity_limit) {
            filtered[i].radial_velocity = mean;
        }
    }
    *mean_velocity = mean;
    return kept;
}
