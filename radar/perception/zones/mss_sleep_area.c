#include "mss_sleep_area.h"

#include <math.h>
#include <string.h>

_Static_assert(offsetof(Fp2MssSleepArea, variation) == 84, "sleep area variation offset");
_Static_assert(offsetof(Fp2MssSleepArea, pending_energy) == 120, "sleep area accumulator offset");
_Static_assert(sizeof(Fp2MssSleepArea) == 128, "sleep area state size");

void fp2_mss_sleep_area_angles(Fp2MssSleepAreaAngles *angles) {
    const unsigned center = FP2_MSS_SLEEP_AREA_ANGLES / 2;
    const double step = 0x1.921fb54442d18p+1 / 240.0;
    angles->sine[center] = 0.0f;
    angles->cosine[center] = 1.0f;
    for (unsigned i = 1; i <= center; ++i) {
        const double azimuth = (double)i * step;
        const float sine = (float)(round(sin(azimuth) * 1000000.0) / 1000000.0);
        const float cosine = (float)(round(cos(azimuth) * 1000000.0) / 1000000.0);
        angles->sine[center + i] = sine;
        angles->sine[center - i] = -sine;
        angles->cosine[center + i] = cosine;
        angles->cosine[center - i] = cosine;
    }
}

static void set_threshold(Fp2MssSleepArea *state, float threshold) {
    state->threshold = threshold;
    state->departure_limit = threshold < 25.0f ? 15 : 30;
}

void fp2_mss_sleep_area_init(Fp2MssSleepArea *state, Fp2MssSleepAreaCalibration *calibration,
                             uint16_t saved_threshold) {
    memset(state, 0, sizeof(*state));
    memset(calibration, 0, sizeof(*calibration));
    state->count = FP2_MSS_SLEEP_AREA_ENERGY_HISTORY;
    state->variation = 10.0f;
    state->threshold = state->stable_reference = state->stable_sum = 15.0f;
    state->departure_limit = 30;
    if (saved_threshold != 0) {
        set_threshold(state, (float)saved_threshold);
    }
}

float fp2_mss_sleep_area_energy(const Fp2MssSleepAreaAngles *angles, const Fp2MssSleepBed *bed,
                                const float heatmap[FP2_MSS_SLEEP_AREA_ANGLES][FP2_MSS_SLEEP_AREA_RANGE_STRIDE]) {
    const float width = (float)bed->width_centimeters / 100.0f;
    const float length = (float)bed->length_centimeters / 100.0f;
    const float half_width = 0.5f * width;
    float offset = 0.0f;
    if (bed->sleep_zone_mount == 1) {
        offset = 0.25f * width;
    } else if (bed->sleep_zone_mount == 2) {
        offset = -0.25f * width;
    }
    if (fp2_mss_sleep_reverse_bed_x(bed)) {
        offset = -offset;
    }

    float energy = 0.0f;
    // At 8 cm per range bin the native 3 m test admits bins 3 through 37.
    for (unsigned bin = 3; bin <= 37; ++bin) {
        const float range = (float)((double)bin * 0.08);
        for (unsigned azimuth = 0; azimuth < FP2_MSS_SLEEP_AREA_ANGLES; ++azimuth) {
            const float x = offset + range * angles->sine[azimuth];
            const float y = range * angles->cosine[azimuth];
            if (x >= -half_width && x <= half_width && y > 0.0f && y <= length) {
                energy += heatmap[azimuth][bin];
            }
        }
    }
    return energy;
}

static float bounded_threshold(float mean) {
    const float threshold = mean + 5.0f;
    if (threshold < 15.0f) {
        return 15.0f;
    }
    if (threshold > 30.0f) {
        return 30.0f;
    }
    return threshold;
}

static void calculate_area(Fp2MssSleepArea *state) {
    const unsigned count = state->count;
    if (state->pending_energy > 0.0f) {
        memmove(state->energy, state->energy + 1, (count - 1) * sizeof(float));
        state->energy[count - 1] = state->pending_energy;
    }
    state->pending_energy = 0.0f;
    float mean = 0.0f;
    for (unsigned i = 0; i < count; ++i) {
        mean += state->energy[i];
    }
    mean /= (float)count;
    float variance = 0.0f;
    for (unsigned i = 0; i < count; ++i) {
        const float delta = state->energy[i] - mean;
        variance += delta * delta;
    }
    const float deviation = (float)sqrt((double)(variance / (float)count));
    state->variation = (deviation / mean) * 100.0f;

    if (state->variation > 60.0f && state->acquired > 0.0f) {
        state->active_frames = 450.0f;
    }
    if (state->active_frames > 0.0f) {
        state->active_frames -= 1.0f;
        if (state->variation > state->threshold) {
            state->below_threshold = 0.0f;
            if (state->presence == 0 && state->variation > 40.0f) {
                state->presence = 1;
            }
        } else if (++state->below_threshold > (float)state->departure_limit) {
            state->presence = 0;
        }
    } else {
        state->below_threshold = 0.0f;
    }

    const float delta = state->variation - state->stable_reference;
    if (state->variation <= 30.0f && !(delta <= -10.0f || delta >= 10.0f)) {
        state->stable_frames += 1.0f;
        state->stable_sum += state->variation;
        if (state->stable_frames >= 1800.0f) {
            set_threshold(state, bounded_threshold(state->stable_sum / state->stable_frames));
            state->stable_reference = 999.0f;
            state->stable_sum = state->stable_frames = 0.0f;
            state->presence = 0;
        }
    } else {
        state->stable_reference = state->variation;
        state->stable_sum = state->stable_frames = 0.0f;
    }
}

static void reset_calibration(Fp2MssSleepAreaCalibration *calibration) {
    calibration->frames = calibration->consecutive_below = calibration->longest_below = 0;
    calibration->maximum = calibration->sum = 0.0f;
    calibration->minimum = 10000.0f;
}

Fp2MssSleepAreaResult fp2_mss_sleep_update_area(Fp2MssSleepArea *state, Fp2MssSleepAreaCalibration *calibration,
                                               float energy, bool acquired, uint16_t departure_limit,
                                               bool configuring_bed) {
    state->pending_energy = energy;
    state->acquired = acquired ? 1.0f : 0.0f;
    state->departure_limit = departure_limit;
    calculate_area(state);

    Fp2MssSleepAreaResult result = {0};
    if (!configuring_bed) {
        calibration->frame_limit = 8000;
    } else if (calibration->frame_limit == 8000) {
        calibration->frame_limit = 200;
        reset_calibration(calibration);
    }
    if (calibration->frames == calibration->frame_limit) {
        if (configuring_bed) {
            const float threshold = bounded_threshold(calibration->sum / (float)calibration->frames);
            result.threshold_to_save = threshold > 0.0f ? (uint16_t)threshold : 0;
            result.save_threshold = true;
            set_threshold(state, (float)result.threshold_to_save);
        }
        reset_calibration(calibration);
    } else {
        ++calibration->frames;
        const float variation = state->variation;
        calibration->sum += variation;
        if (variation > calibration->maximum) {
            calibration->maximum = variation;
        }
        if (variation < calibration->minimum) {
            calibration->minimum = variation;
        }
        if (variation < state->threshold) {
            ++calibration->consecutive_below;
            if (calibration->consecutive_below > calibration->longest_below) {
                calibration->longest_below = calibration->consecutive_below;
            }
        } else {
            calibration->consecutive_below = 0;
        }
    }
    result.energy = state->energy[state->count - 1];
    result.variation = state->variation;
    result.threshold = state->threshold;
    result.presence = state->presence != 0;
    return result;
}
