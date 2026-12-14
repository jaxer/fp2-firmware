#include "dss_points.h"

_Static_assert(sizeof(Fp2RadarPoint) == 20, "shared point record must be 20 bytes");
_Static_assert(sizeof(Fp2DssPointBanks) == 5200, "shared banks must be 2600 bytes each");

void fp2_dss_format_point(const Fp2DssPointScale *scale, const Fp2DssDetection *detection,
                           Fp2RadarPoint *point) {
    int32_t doppler_bin = detection->doppler_bin;
    if (detection->doppler_bin > (scale->doppler_bins >> 1)) {
        doppler_bin -= (int32_t)scale->doppler_bins;
    }
    *point = (Fp2RadarPoint){
        .range = (float)detection->range_bin * scale->range_step,
        .azimuth = detection->azimuth,
        .elevation = detection->elevation,
        .radial_velocity = (float)doppler_bin * scale->velocity_step,
        .snr = detection->score * 8.0f,
    };
}

bool fp2_dss_build_point_frame(Fp2DssPointBanks *banks, uint32_t dss_address,
                               uint32_t frame_number, const Fp2DssPointScale *scale,
                               const Fp2DssDetection *dynamic, size_t dynamic_count,
                               const Fp2RadarPoint *stationary, size_t static_count,
                               Fp2RadarFrameDescriptor *frame) {
    if (dynamic_count > FP2_DSS_FRAME_POINTS ||
        static_count > FP2_DSS_FRAME_POINTS - dynamic_count ||
        (dynamic_count && (!dynamic || !scale || !scale->doppler_bins ||
                           scale->doppler_bins > UINT16_MAX + UINT32_C(1))) ||
        (static_count && !stationary)) {
        return false;
    }

    const Fp2RadarFrameDescriptor storage = {
        .dss_address = dss_address,
        .dynamic_count = 2 * FP2_DSS_FRAME_POINTS,
    };
    Fp2RadarPointSpan span;
    if (!fp2_radar_point_span(&storage, &span)) {
        return false;
    }
    for (size_t i = 0; i < dynamic_count; ++i) {
        if (dynamic[i].doppler_bin >= scale->doppler_bins) {
            return false;
        }
    }

    uint32_t slot = frame_number & 1;
    Fp2RadarPoint *points = banks->slots[slot];
    for (size_t i = 0; i < dynamic_count; ++i) {
        fp2_dss_format_point(scale, &dynamic[i], &points[i]);
    }
    for (size_t i = 0; i < static_count; ++i) {
        points[dynamic_count + i] = stationary[i];
    }
    for (size_t i = dynamic_count + static_count; i < FP2_DSS_FRAME_POINTS; ++i) {
        points[i] = (Fp2RadarPoint){0};
    }

    *frame = (Fp2RadarFrameDescriptor){
        .dss_address = dss_address + slot * sizeof(banks->slots[0]),
        .dynamic_count = (uint32_t)dynamic_count,
        .static_count = (uint32_t)static_count,
        .frame_number = frame_number,
    };
    return true;
}
