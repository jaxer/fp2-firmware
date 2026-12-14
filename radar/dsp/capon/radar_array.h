#ifndef FP2_RADAR_ARRAY_H
#define FP2_RADAR_ARRAY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Array/calibration values shared by pure DSP kernels and platform codecs.
enum { FP2_RADAR_ANTENNAS = 12, FP2_RADAR_PHASE_RECORD_SIZE = 98 };

typedef struct {
    float imaginary;
    float real;
} Fp2RadarComplexImRe;

typedef struct {
    int8_t azimuth[FP2_RADAR_ANTENNAS];
    int8_t elevation[FP2_RADAR_ANTENNAS];
} Fp2RadarAntennaGeometry;

typedef struct {
    float range_bias;
    Fp2RadarComplexImRe pairs[FP2_RADAR_ANTENNAS];
} Fp2RadarPhaseCalibration;

typedef struct {
    Fp2RadarAntennaGeometry geometry;
    Fp2RadarPhaseCalibration calibration;
} Fp2RadarAntennaConfig;

extern const Fp2RadarAntennaGeometry fp2_radar_normal_geometry;

#endif
