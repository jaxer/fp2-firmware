#ifndef FP2_DSS_SLEEP_RANGE_H
#define FP2_DSS_SLEEP_RANGE_H

#include "dss_sleep_signal.h"

enum { FP2_DSS_SLEEP_RANGE_HISTORY = 10 };
enum {
    FP2_DSS_SLEEP_CUBE_RANGES = 128,
    FP2_DSS_SLEEP_CUBE_CHIRPS = 144,
    FP2_DSS_SLEEP_CUBE_RX = 4,
};

// Shared BPM gather for the MSS uniform-history writer and the DSP history
// deposit. IQ16 sums wrap as signed 16-bit values.
static inline int16_t fp2_sleep_wrap_iq(int32_t value) {
    const uint16_t low=(uint16_t)value;
    return (int16_t)(low>INT16_MAX ? (int32_t)low-65536 : low);
}

static inline bool fp2_dss_sleep_gather_sample(const Fp2DssIq16 *cube, int16_t center,
                               Fp2DssIq16 sample[FP2_DSS_SLEEP_SIGNAL_CELLS])
{
    if (center < 2 || center >= FP2_DSS_SLEEP_CUBE_RANGES - 2) {
        return false;
    }

    static const uint8_t sum_index[] = {3, 1, 2, 0};
    static const uint8_t difference_index[] = {9, 5, 8, 4};
    static const uint8_t tx1_index[] = {11, 7, 10, 6};
    cube += (center - 2) * (FP2_DSS_SLEEP_CUBE_CHIRPS * FP2_DSS_SLEEP_CUBE_RX);
    for (unsigned range = 0; range < FP2_DSS_SLEEP_SIGNAL_RANGES; ++range) {
        for (unsigned rx = 0; rx < FP2_DSS_SLEEP_CUBE_RX; ++rx) {
            const Fp2DssIq16 plus = cube[rx];
            const Fp2DssIq16 tx1 = cube[FP2_DSS_SLEEP_CUBE_RX + rx];
            const Fp2DssIq16 minus = cube[2 * FP2_DSS_SLEEP_CUBE_RX + rx];
            const int32_t polarity = (rx & 1u) ? -1 : 1;
            sample[sum_index[rx]] = (Fp2DssIq16) {
                fp2_sleep_wrap_iq(polarity * (((int32_t)plus.imaginary + minus.imaginary) / 2)),
                fp2_sleep_wrap_iq(polarity * (((int32_t)plus.real + minus.real) / 2)),
            };
            sample[difference_index[rx]] = (Fp2DssIq16) {
                fp2_sleep_wrap_iq(polarity * (((int32_t)plus.imaginary - minus.imaginary) / 2)),
                fp2_sleep_wrap_iq(polarity * (((int32_t)plus.real - minus.real) / 2)),
            };
            sample[tx1_index[rx]] = (Fp2DssIq16) {
                fp2_sleep_wrap_iq(polarity * tx1.imaginary),
                fp2_sleep_wrap_iq(polarity * tx1.real),
            };
        }
        cube += FP2_DSS_SLEEP_CUBE_CHIRPS * FP2_DSS_SLEEP_CUBE_RX;
        sample += FP2_DSS_SLEEP_SIGNAL_ANTENNAS;
    }
    return true;
}

// Select the center of the five-range vital-sign window. Zero entries in
// the history are missing candidates. A tie favors the earliest entry.
// The configured bin replaces the voted candidate before the previous-range
// gate. Once selected, the center stays put if the new bin is one step away
// or the vote has fewer than four entries. Seed previous with zero.
int16_t fp2_dss_sleep_select_range(const uint8_t observations[FP2_DSS_SLEEP_RANGE_HISTORY],
                                    int16_t fallback, bool fixed, int16_t configured, int16_t previous);

// Decode the first BPM group from each of the five ranges around center.
// The cube is range-major, followed by physical chirp and RX index. The
// output is one sample of the vital history, with 12 virtual RX per range.
bool fp2_dss_sleep_gather_range(const Fp2DssIq16 *cube, int16_t center,
                               Fp2DssIq16 sample[FP2_DSS_SLEEP_SIGNAL_CELLS]);

typedef struct {
    Fp2DssIq16 tx1[FP2_DSS_SLEEP_CUBE_RANGES][FP2_DSS_SLEEP_CUBE_RX];
} Fp2DssSleepRangeActivity;

// Sum the first TX1 chirp into the 16-bit range background. Zero the sums
// at the start of each collection period.
void fp2_dss_sleep_range_accumulate(Fp2DssSleepRangeActivity *activity, const Fp2DssIq16 *cube);

// Compare the current TX1 chirp with the 90-frame background. Return the
// strongest strict local maximum in [first, limit), or fallback.
uint8_t fp2_dss_sleep_range_motion_peak(const Fp2DssSleepRangeActivity *activity,
                                        const Fp2DssIq16 *cube, uint8_t first, uint8_t limit, uint8_t fallback);

typedef struct {
    Fp2DssSleepRangeActivity background;
    uint32_t frames;
    int16_t previous;
    uint8_t last_motion_peak;
    uint8_t observations[FP2_DSS_SLEEP_RANGE_HISTORY];
} Fp2DssSleepRangeTracker;

// Start with a zeroed tracker. The first call uses the default bin
// before applying the manual range selection, if enabled.
int16_t fp2_dss_sleep_track_range(Fp2DssSleepRangeTracker *state, const Fp2DssIq16 *cube,
                                   float range_step, float target_distance, bool fixed, int16_t configured);

// Wider search for the uniform history: seated targets through 2 m (2.2 m limit).
int16_t fp2_dss_sleep_track_uniform_range(Fp2DssSleepRangeTracker *state,const Fp2DssIq16 *cube,
    float step,float target,bool fixed,int16_t configured);

// The deployed sleep clock is fixed for the duration of a run. Reuse
// range state across mutually exclusive modes, never across restarts.
typedef struct {
    struct { int32_t imaginary, real; } tx1[FP2_DSS_SLEEP_CUBE_RANGES][FP2_DSS_SLEEP_CUBE_RX];
    uint32_t frames;
    int16_t previous;
    uint8_t last_motion_peak;
    uint8_t observations[FP2_DSS_SLEEP_RANGE_HISTORY];
} Fp2DssSleepWideRangeTracker;

int16_t fp2_dss_sleep_track_wide_range(Fp2DssSleepWideRangeTracker *state, const Fp2DssIq16 *cube,
    float step, float target, bool fixed, int16_t configured);

#endif
