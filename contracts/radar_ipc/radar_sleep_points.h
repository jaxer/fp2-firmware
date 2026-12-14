#ifndef FP2_RADAR_SLEEP_POINTS_H
#define FP2_RADAR_SLEEP_POINTS_H

#include <stddef.h>
#include <stdint.h>

enum { FP2_RADAR_SLEEP_POINT_CAPACITY = 750 };

typedef struct {
    float range;
    float azimuth;
    float elevation;
    float radial_velocity;
} Fp2RadarSleepPolarPoint;

typedef struct {
    int16_t snr;
    int16_t noise;
} Fp2RadarSleepPointQuality;

typedef struct {
    uint32_t count;
    uint32_t dynamic_count;
    uint32_t static_count;
    Fp2RadarSleepPolarPoint points[FP2_RADAR_SLEEP_POINT_CAPACITY];
    Fp2RadarSleepPointQuality quality[FP2_RADAR_SLEEP_POINT_CAPACITY];
    uint32_t benchmark_address;
} Fp2RadarSleepPoints;

_Static_assert(offsetof(Fp2RadarSleepPoints, points) == 12, "Mode 9 point array");
_Static_assert(offsetof(Fp2RadarSleepPoints, quality) == 12012, "Mode 9 quality array");
_Static_assert(offsetof(Fp2RadarSleepPoints, benchmark_address) == 15012, "Mode 9 benchmark address");
_Static_assert(sizeof(Fp2RadarSleepPoints) == 15016, "Mode 9 inner point record");

#endif
