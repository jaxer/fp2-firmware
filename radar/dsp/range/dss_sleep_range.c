#include "dss_sleep_range.h"

enum {
    CUBE_ROW = FP2_DSS_SLEEP_CUBE_CHIRPS * FP2_DSS_SLEEP_CUBE_RX,
    ACTIVITY_FRAMES = 90,
    INITIAL_RANGE = 15,
};

static int16_t signed_iq(int32_t value)
{
    const uint16_t low = (uint16_t)value;
    return (int16_t)(low > INT16_MAX ? (int32_t)low - 65536 : low);
}

bool fp2_dss_sleep_gather_range(const Fp2DssIq16 *cube, int16_t center,
                               Fp2DssIq16 sample[FP2_DSS_SLEEP_SIGNAL_CELLS]) {
    return fp2_dss_sleep_gather_sample(cube,center,sample);
}

int16_t fp2_dss_sleep_select_range(const uint8_t observations[FP2_DSS_SLEEP_RANGE_HISTORY],
                                    int16_t fallback, bool fixed, int16_t configured, int16_t previous) {
    int16_t selected = fallback;
    unsigned best = 0;
    for (size_t i = 0; i < FP2_DSS_SLEEP_RANGE_HISTORY; ++i) {
        const uint8_t candidate = observations[i];
        if (candidate == 0) {
            continue;
        }
        unsigned votes = 0;
        for (size_t j = 0; j < FP2_DSS_SLEEP_RANGE_HISTORY; ++j) {
            votes += candidate == observations[j];
        }
        if (votes > best) {
            best = votes;
            selected = candidate;
        }
    }

    if (fixed) {
        selected = configured;
    }
    const int difference = (int)selected - previous;
    if (previous > 0 && (best < 4 || (difference > -2 && difference < 2))) {
        selected = previous;
    }
    return selected;
}

void fp2_dss_sleep_range_accumulate(Fp2DssSleepRangeActivity *activity, const Fp2DssIq16 *cube)
{
    const Fp2DssIq16 *tx1 = cube + FP2_DSS_SLEEP_CUBE_RX;
    for (unsigned range = 0; range < FP2_DSS_SLEEP_CUBE_RANGES; ++range) {
        for (unsigned rx = 0; rx < FP2_DSS_SLEEP_CUBE_RX; ++rx) {
            Fp2DssIq16 *sum = &activity->tx1[range][rx];
            sum->imaginary = signed_iq((int32_t)sum->imaginary + tx1[rx].imaginary);
            sum->real = signed_iq((int32_t)sum->real + tx1[rx].real);
        }
        tx1 += CUBE_ROW;
    }
}

uint8_t fp2_dss_sleep_range_motion_peak(const Fp2DssSleepRangeActivity *activity,
                                        const Fp2DssIq16 *cube, uint8_t first, uint8_t limit, uint8_t fallback)
{
    if (first < 1 || limit >= FP2_DSS_SLEEP_CUBE_RANGES || first >= limit) {
        return fallback;
    }
    float power[FP2_DSS_SLEEP_CUBE_RANGES];
    for (unsigned range = first - 1; range <= limit; ++range) {
        int32_t imaginary = 0;
        int32_t real = 0;
        const Fp2DssIq16 *tx1 = cube + range * CUBE_ROW + FP2_DSS_SLEEP_CUBE_RX;
        for (unsigned rx = 0; rx < FP2_DSS_SLEEP_CUBE_RX; ++rx) {
            imaginary += activity->tx1[range][rx].imaginary / ACTIVITY_FRAMES - tx1[rx].imaginary;
            real += activity->tx1[range][rx].real / ACTIVITY_FRAMES - tx1[rx].real;
        }
        const float q = signed_iq(imaginary);
        const float i = signed_iq(real);
        power[range] = i * i + q * q;
    }

    float strongest = 0.0f;
    for (unsigned range = first; range < limit; ++range) {
        const float candidate = power[range];
        if (candidate > strongest && candidate > power[range - 1] && candidate > power[range + 1]) {
            strongest = candidate;
            fallback = (uint8_t)range;
        }
    }
    return fallback;
}

static int16_t track_range(Fp2DssSleepRangeTracker *state, const Fp2DssIq16 *cube,
                                   float range_step, float target_distance, bool fixed, int16_t configured, double maximum_range) {
    int16_t candidate = INITIAL_RANGE;
    if (state->frames < ACTIVITY_FRAMES) {
        if (state->frames != 0) {
            candidate = (int16_t)(target_distance / range_step);
        }
        fp2_dss_sleep_range_accumulate(&state->background, cube);
    } else {
        if (state->frames % ACTIVITY_FRAMES == 0) {
            const uint8_t first = (uint8_t)(0.3 / range_step);
            const uint8_t limit = (uint8_t)(maximum_range / range_step);
            state->last_motion_peak = fp2_dss_sleep_range_motion_peak(&state->background, cube, first, limit, 0);
            for (size_t i = 1; i < FP2_DSS_SLEEP_RANGE_HISTORY; ++i) {
                state->observations[i - 1] = state->observations[i];
            }
            state->observations[FP2_DSS_SLEEP_RANGE_HISTORY - 1] = state->last_motion_peak;
            for (size_t range = 0; range < FP2_DSS_SLEEP_CUBE_RANGES; ++range) {
                const Fp2DssIq16 *tx1 = cube + range * CUBE_ROW + FP2_DSS_SLEEP_CUBE_RX;
                for (unsigned rx = 0; rx < FP2_DSS_SLEEP_CUBE_RX; ++rx) {
                    state->background.tx1[range][rx] = tx1[rx];
                }
            }
        } else {
            fp2_dss_sleep_range_accumulate(&state->background, cube);
        }
        candidate = state->last_motion_peak;
    }
    ++state->frames;
    state->previous = fp2_dss_sleep_select_range(state->observations, candidate, fixed, configured, state->previous);
    return state->previous;
}

int16_t fp2_dss_sleep_track_range(Fp2DssSleepRangeTracker *state,const Fp2DssIq16 *cube,
    float step,float target,bool fixed,int16_t configured) {
    return track_range(state,cube,step,target,fixed,configured,0x1.ccccc66666666p+0);
}
int16_t fp2_dss_sleep_track_uniform_range(Fp2DssSleepRangeTracker *state,const Fp2DssIq16 *cube,
    float step,float target,bool fixed,int16_t configured) {
    return track_range(state,cube,step,target,fixed,configured,2.2);
}

// fp2_dss_sleep_track_range wraps each signed IQ16 background sum before
// dividing by 90, so constant clutter above 364 counts can look like fresh
// motion. This tracker keeps 32-bit sums instead.
// Keep the division per receiver, with truncation toward zero. Bounds
// are 90*32768 for each sum and 4*65535 for the combined residual.
int16_t fp2_dss_sleep_track_wide_range(Fp2DssSleepWideRangeTracker *state, const Fp2DssIq16 *cube,
                                        float step, float target, bool fixed, int16_t configured) {
    const bool vote = state->frames != 0 && state->frames % ACTIVITY_FRAMES == 0;
    int16_t candidate = state->frames >= ACTIVITY_FRAMES ? state->last_motion_peak :
        state->frames ? (int16_t)(target / step) : INITIAL_RANGE;
    if (vote) {
        const uint8_t first = (uint8_t)(0.3 / step);
        const uint8_t limit = (uint8_t)(0x1.ccccc66666666p+0 / step);
        float strongest = 0, left = 0, middle = 0;
        candidate = 0;
        // Score only the 0.3..1.8 m search interval and its two guard bins.
        // Consume the old mean before seeding the next block below.
        if (first >= 1 && first < limit && limit < FP2_DSS_SLEEP_CUBE_RANGES) {
            for (unsigned r = first-1; r <= limit; ++r) {
                const Fp2DssIq16 *tx1 = cube + r*CUBE_ROW + FP2_DSS_SLEEP_CUBE_RX;
                int32_t q = 0, i = 0;
                for (unsigned rx = 0; rx < FP2_DSS_SLEEP_CUBE_RX; ++rx) {
                    q += state->tx1[r][rx].imaginary / ACTIVITY_FRAMES - tx1[rx].imaginary;
                    i += state->tx1[r][rx].real / ACTIVITY_FRAMES - tx1[rx].real;
                }
                const float right = (float)i*i + (float)q*q;
                if (r > first && middle > left && middle > right && middle > strongest) {
                    strongest = middle;
                    candidate = (int16_t)(r-1);
                }
                left = middle;
                middle = right;
            }
        }
        for (size_t j = 1; j < FP2_DSS_SLEEP_RANGE_HISTORY; ++j)
            state->observations[j-1] = state->observations[j];
        state->observations[FP2_DSS_SLEEP_RANGE_HISTORY-1] = (uint8_t)candidate;
        state->last_motion_peak = (uint8_t)candidate;
    }
    for (unsigned r = 0; r < FP2_DSS_SLEEP_CUBE_RANGES; ++r) {
        const Fp2DssIq16 *tx1 = cube + r*CUBE_ROW + FP2_DSS_SLEEP_CUBE_RX;
        for (unsigned rx = 0; rx < FP2_DSS_SLEEP_CUBE_RX; ++rx) {
            state->tx1[r][rx].imaginary = (vote ? 0 : state->tx1[r][rx].imaginary) + tx1[rx].imaginary;
            state->tx1[r][rx].real = (vote ? 0 : state->tx1[r][rx].real) + tx1[rx].real;
        }
    }
    ++state->frames;
    state->previous = fp2_dss_sleep_select_range(state->observations, candidate, fixed, configured, state->previous);
    return state->previous;
}
