#ifndef FP2_RADAR_SLEEP_RESULT_BUFFERS_H
#define FP2_RADAR_SLEEP_RESULT_BUFFERS_H

#include "radar_sleep_points.h"

enum {
    FP2_RADAR_SLEEP_HEATMAP_ANGLES = 187,
    FP2_RADAR_SLEEP_HEATMAP_RANGES = 128,
};

typedef struct {
    uint32_t dynamic_points;
    uint32_t dynamic_heatmap_cycles;
    uint32_t dynamic_detection_cycles;
    uint32_t dynamic_angle_doppler_cycles;
    uint32_t static_points;
    uint32_t static_heatmap_cycles;
    uint32_t static_detection_cycles;
    uint32_t static_angle_cycles;
} Fp2RadarSleepBenchmarks;

typedef struct {
    uint8_t subframe;
    uint8_t reserved[15];
    Fp2RadarSleepPoints cloud;
    uint32_t heatmap_format;
    uint32_t heatmap_cells;
    uint32_t heatmap_address;
} Fp2RadarSleepPointBuffer;

typedef struct {
    uint32_t frame_number;
    uint32_t frame_started_cycles;
    uint32_t frame_finished_cycles;
    uint32_t frame_microseconds;
    uint32_t processing_microseconds;
    Fp2RadarSleepBenchmarks timing;
} Fp2RadarSleepStatsBuffer;

typedef struct {
    float power[FP2_RADAR_SLEEP_HEATMAP_ANGLES][FP2_RADAR_SLEEP_HEATMAP_RANGES];
} Fp2RadarSleepHeatmapBuffer;

_Static_assert(offsetof(Fp2RadarSleepPointBuffer, cloud) == 16, "Sleep point header size");
_Static_assert(offsetof(Fp2RadarSleepPointBuffer, heatmap_address) == 0x3ac0, "Sleep heatmap address offset");
_Static_assert(sizeof(Fp2RadarSleepPointBuffer) == 0x3ac4, "Sleep point buffer size");
_Static_assert(sizeof(Fp2RadarSleepBenchmarks) == 32, "Sleep benchmark row size");
_Static_assert(sizeof(Fp2RadarSleepStatsBuffer) == 52, "Sleep stats buffer size");
_Static_assert(offsetof(Fp2RadarSleepHeatmapBuffer, power) == 0, "Sleep heatmap array offset");

#endif
