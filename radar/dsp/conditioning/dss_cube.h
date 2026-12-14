#ifndef FP2_RADAR_DSS_CUBE_H
#define FP2_RADAR_DSS_CUBE_H

#include "dss_doppler.h"

enum { FP2_DSS_ACTIVE_LOOPS = 64, FP2_DSS_CLUTTER_FRAMES = 8 };

typedef enum {
    FP2_DSS_CLUTTER_RETAIN_OUTPUT = 0,
    FP2_DSS_CLUTTER_PREVIOUS_TWO = 1,
    FP2_DSS_CLUTTER_PREVIOUS_EIGHT = 2,
    FP2_DSS_CLUTTER_CURRENT_MEAN = 3,
    FP2_DSS_CLUTTER_FRAME_HISTORY = 4,
} Fp2DssClutterMode;

enum { FP2_DSS_CUBE_ROW_MAJOR = 0, FP2_DSS_CUBE_RANGE_MAJOR = 1 };

// Row major: [loop][antenna][range]. Range major: [range][loop][antenna].
// Zero initialization selects the row-major layout (used by fall mode).
typedef struct {
    Fp2DssIq16 *bins;
    size_t capacity;
    uint16_t range_count;
    uint16_t loop_count;
    uint8_t antenna_count;
    uint8_t layout;
} Fp2DssRadarCube;

enum { FP2_DSS_HISTORY_PLANES = 0, FP2_DSS_HISTORY_RANGE_BANKS = 1 };

typedef struct {
    Fp2DssIq16 *planes[FP2_DSS_CLUTTER_FRAMES];
    size_t plane_samples;
    uint8_t oldest;
    uint8_t layout;
    uint16_t split_range;
} Fp2DssClutterHistory;

// Store the retained prefix of one receiver's range FFT. A loop contains
// one chirp per transmitter. Number antennas by transmitter slot, then by
// receiver within the slot. The cube requires a nonzero, even antenna count
// up to FP2_RADAR_ANTENNAS and up to 1024 range bins. Capacity is in samples.
// The spectrum and cube storage must be disjoint.
bool fp2_dss_cube_store_spectrum(const Fp2DssRadarCube *cube, uint16_t loop,
                                 uint8_t antenna, const Fp2DssIq16 *spectrum,
                                 size_t spectrum_count);

// Gather one bin into consecutive chirps per antenna in the lane order used
// by the covariance and Doppler kernels. The gather reverses the two packed
// halfwords from the FFT.
// The destination and cube storage must be disjoint.
bool fp2_dss_cube_gather_range(const Fp2DssRadarCube *cube, uint16_t range,
                               Fp2DssIq16 *chirps, size_t capacity);

// Bind eight disjoint frame planes and clear the history. Each plane stores
// [antenna][range] in gather lane order and must contain antenna_count *
// range_count samples. Initialization selects this plane layout.
// In RANGE_BANKS layout, planes[0] and planes[1] instead hold
// [range][antenna][frame] in gather lane order, split at split_range;
// the other pointers are unused. The normal workspace binds these two banks.
bool fp2_dss_clutter_init(Fp2DssClutterHistory *history, const Fp2DssRadarCube *cube,
                          Fp2DssIq16 *const planes[FP2_DSS_CLUTTER_FRAMES], size_t plane_capacity);

// Produce 64 conditioned chirps per antenna in gather lane order. Modes 1
// and 2 subtract a trailing mean from the next chirp, so the input must
// have 66 or 72 loops, respectively. Mode 3 subtracts the rounded mean of
// the current 64 chirps. Mode 0 retains the contents of the output buffer.
// Mode 4 subtracts the mean of the eight prior frames. The history remains
// fixed until the caller commits this frame. Keep the output disjoint from
// the cube and history.
bool fp2_dss_cube_condition_range(const Fp2DssRadarCube *cube, uint16_t range,
                                  Fp2DssClutterMode mode, const Fp2DssClutterHistory *history,
                                  Fp2DssIq16 *chirps, size_t capacity);

// After all passes through a completed cube, replace the oldest plane with
// the uncompensated means of the first 64 chirps of this frame.
bool fp2_dss_clutter_commit(Fp2DssClutterHistory *history, const Fp2DssRadarCube *cube);

#endif
