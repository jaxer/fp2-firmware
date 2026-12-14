#ifndef FP2_RADAR_DSS_POINTS_H
#define FP2_RADAR_DSS_POINTS_H

#include "radar_points.h"

#define FP2_DSS_FRAME_POINTS FP2_RADAR_FRAME_POINTS

typedef struct {
    uint16_t range_bin;
    uint16_t doppler_bin;
    float azimuth;
    float elevation;
    float score;
} Fp2DssDetection;

typedef struct {
    uint32_t doppler_bins;
    float range_step;
    float velocity_step;
} Fp2DssPointScale;

typedef struct {
    Fp2RadarPoint slots[2][FP2_DSS_FRAME_POINTS];
} Fp2DssPointBanks;

// The detection's Doppler bin must be within the configured FFT length.
void fp2_dss_format_point(const Fp2DssPointScale *scale, const Fp2DssDetection *detection,
                           Fp2RadarPoint *point);

// Format the ordered dynamic detections, append the prepared static points
// and clear the unused records in the frame's parity slot. The two input
// arrays must be disjoint from banks. Invalid inputs leave both outputs alone.
// The caller supplies the DSS address of banks and owns the slot until the
// mailbox acknowledgment. Synchronize shared memory before publishing frame.
bool fp2_dss_build_point_frame(Fp2DssPointBanks *banks, uint32_t dss_address,
                               uint32_t frame_number, const Fp2DssPointScale *scale,
                               const Fp2DssDetection *dynamic, size_t dynamic_count,
                               const Fp2RadarPoint *stationary, size_t static_count,
                               Fp2RadarFrameDescriptor *frame);

#endif
