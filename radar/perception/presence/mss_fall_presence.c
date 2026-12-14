#include "mss_fall_presence.h"

#include <math.h>
#include <string.h>

enum {
    MOTION_HOLD_FRAMES = 100,
    LEARNING_DELAY_FRAMES = 150,
    EXPLICIT_CAPTURE_FRAMES = 100,
    BACKGROUND_CAPTURE_FRAMES = 450,
    BACKGROUND_PEAK_FRAMES = 300,
    BIN_PEAK_LIMIT = 60,
    MIN_LEVEL_THRESHOLD = 15,
    MAX_LEVEL_THRESHOLD = 30,
};

static uint16_t level_sample(float value) {
    // VCVT to unsigned saturates first, then the halfword store keeps the low bits.
    if (!(value > 0.0f)) {
        return 0;
    }
    if (value >= 0x1p32f) {
        return UINT16_MAX;
    }
    return (uint16_t)(uint32_t)value;
}

static void background_rounds(Fp2RadarFallPresence *state, uint8_t rounds) {
    state->background_enabled = rounds != 0;
    state->background_rounds = rounds;
}

static void reset_evaluation(Fp2RadarFallPresence *state) {
    state->evaluation_frames = 0;
    state->longest_quiet_bins = 0;
    state->quiet_bins = 0;
    state->weak_frames = 0;
}

static void evaluate_presence(Fp2RadarFallPresence *state, const Fp2RadarFallFrameMessage *frame) {
    const float level = frame->presence_level;
    const bool strong = level > 60.0f;
    if (strong) {
        state->motion = true;
        state->motion_hold = MOTION_HOLD_FRAMES;
        if (!state->evaluation_running || state->presence) {
            state->evaluation_running = true;
            reset_evaluation(state);
            background_rounds(state, 0);
        }
    } else {
        if (state->motion_hold != 0) {
            --state->motion_hold;
        }
        if (state->motion_hold == 0) {
            state->motion = false;
        }
    }

    if (!state->evaluation_running) {
        return;
    }
    ++state->evaluation_frames;
    if (!state->presence) {
        state->acquisition_hits = strong ? state->acquisition_hits + 1 : 0;
        if (state->acquisition_hits > 2) {
            state->presence = true;
            state->presence_seen = true;
        }
        if (state->evaluation_frames > 4 || state->presence) {
            state->evaluation_running = false;
            state->evaluation_frames = 0;
            state->acquisition_hits = 0;
        }
        return;
    }

    bool active_bin = false;
    for (size_t i = 0; i < FP2_RADAR_FALL_ENERGY_BINS; ++i) {
        if (frame->presence_bins[i] > state->threshold.bins[i]) {
            active_bin = true;
            break;
        }
    }
    state->quiet_bins = active_bin ? 0 : state->quiet_bins + 1;
    if (state->longest_quiet_bins < state->quiet_bins) {
        state->longest_quiet_bins = state->quiet_bins;
    }
    if (state->weak_frames < state->weak_limit) {
        state->weak_frames = level > state->threshold.level ? 0 : state->weak_frames + 1;
    }
    if (state->quiet_bins >= 30 || state->weak_frames >= state->weak_limit) {
        state->presence = false;
        state->motion = false;
    }
    if (state->evaluation_frames >= 600 || !state->presence) {
        state->evaluation_running = false;
        reset_evaluation(state);
        background_rounds(state, state->presence);
    }
}

static void update_ambient_threshold(Fp2RadarFallPresence *state, float level) {
    const uint16_t sample = level_sample(level);
    if (state->ambient_count < FP2_RADAR_FALL_AMBIENT_SAMPLES) {
        state->ambient[state->ambient_count++] = sample;
        return;
    }
    memmove(state->ambient, state->ambient + 1, sizeof(state->ambient) - sizeof(sample));
    state->ambient[FP2_RADAR_FALL_AMBIENT_SAMPLES - 1] = sample;
    float sum = 0.0f;
    float minimum = 10000.0f;
    float maximum = 0.0f;
    for (size_t i = 0; i < FP2_RADAR_FALL_AMBIENT_SAMPLES; ++i) {
        const float value = state->ambient[i];
        sum += value;
        if (minimum > value) {
            minimum = value;
        }
        if (maximum < value) {
            maximum = value;
        }
    }
    const float mean = sum / FP2_RADAR_FALL_AMBIENT_SAMPLES;
    float squared_deviations = 0.0f;
    for (size_t i = 0; i < FP2_RADAR_FALL_AMBIENT_SAMPLES; ++i) {
        const float delta = state->ambient[i] - mean;
        squared_deviations += delta * delta;
    }
    const float deviation = (float)sqrt((double)(squared_deviations / (FP2_RADAR_FALL_AMBIENT_SAMPLES - 1)));
    if (deviation >= 5.0f || maximum - minimum > 15.0f) {
        state->stable_windows = 0;
        return;
    }
    if (++state->stable_windows < 1200) {
        return;
    }

    state->ambient_count = 0;
    state->stable_windows = 0;
    memset(state->ambient, 0, sizeof(state->ambient));
    background_rounds(state, 1);
    if (maximum <= MAX_LEVEL_THRESHOLD) {
        state->motion = false;
        state->presence = false;
    }
    if (mean < MIN_LEVEL_THRESHOLD) {
        const uint16_t threshold = (uint16_t)(mean * 2.0f);
        state->threshold.level = threshold < MIN_LEVEL_THRESHOLD ? MIN_LEVEL_THRESHOLD : threshold;
    } else if (mean + MIN_LEVEL_THRESHOLD <= MAX_LEVEL_THRESHOLD) {
        state->threshold.level = (uint16_t)(mean + MIN_LEVEL_THRESHOLD);
    }
    if (state->threshold.level > MAX_LEVEL_THRESHOLD) {
        state->threshold.level = MAX_LEVEL_THRESHOLD;
    }
}

static uint16_t bin_threshold(size_t bin, uint16_t level) {
    if (bin == 0) {
        return level < 80 ? 80 : level;
    }
    return level < 40 ? 40 : (level > 80 ? 80 : level);
}

static bool learn_explicit_baseline(Fp2RadarFallPresence *state, const Fp2RadarFallFrameMessage *frame,
                                    Fp2RadarFallPresenceBaseline *baseline) {
    state->motion = false;
    state->presence = false;
    background_rounds(state, 0);
    if (state->learning_delay < LEARNING_DELAY_FRAMES) {
        if (++state->learning_delay == LEARNING_DELAY_FRAMES) {
            state->calibration = (Fp2RadarFallPresenceThresholds){0};
            state->explicit_samples = 0;
        }
        return false;
    }
    if (++state->explicit_samples != EXPLICIT_CAPTURE_FRAMES) {
        state->calibration.level = level_sample(state->calibration.level + frame->presence_level);
        for (size_t i = 0; i < FP2_RADAR_FALL_ENERGY_BINS; ++i) {
            if (frame->presence_bins[i] > state->calibration.bins[i]) {
                state->calibration.bins[i] = level_sample(frame->presence_bins[i]);
            }
        }
        return false;
    }

    const double mean = (double)(state->calibration.level / (float)EXPLICIT_CAPTURE_FRAMES) + 0.5;
    const double threshold = mean < MIN_LEVEL_THRESHOLD ? mean * 2.0 : mean + MIN_LEVEL_THRESHOLD;
    state->threshold.level = (uint16_t)threshold;
    if (state->threshold.level < MIN_LEVEL_THRESHOLD) {
        state->threshold.level = MIN_LEVEL_THRESHOLD;
    }
    if (state->threshold.level > MAX_LEVEL_THRESHOLD) {
        state->threshold.level = MAX_LEVEL_THRESHOLD;
    }
    for (size_t i = 0; i < FP2_RADAR_FALL_ENERGY_BINS; ++i) {
        const uint16_t peak = state->calibration.bins[i];
        const uint16_t level = i == 0 ? (uint16_t)(peak * 2u) : (uint16_t)(peak + 15u);
        state->threshold.bins[i] = bin_threshold(i, level);
        baseline->bins[i] = (uint8_t)state->threshold.bins[i];
    }
    baseline->level = (uint8_t)state->threshold.level;
    state->saved_threshold = state->threshold;
    state->saved_valid = true;
    state->explicit_samples = 0;
    state->learning_delay = 0;
    return true;
}

static void learn_background_bins(Fp2RadarFallPresence *state, const Fp2RadarFallFrameMessage *frame) {
    const float level = frame->presence_level;
    if (!state->background_enabled || state->background_rounds == 0) {
        state->learning_delay = 0;
        return;
    }
    if (state->learning_delay < LEARNING_DELAY_FRAMES) {
        if (!(level <= state->threshold.level)) {
            state->learning_delay = 0;
        } else if (++state->learning_delay == LEARNING_DELAY_FRAMES) {
            state->calibration = (Fp2RadarFallPresenceThresholds){0};
            state->background_samples = 0;
        }
        return;
    }
    ++state->background_samples;
    if (state->background_samples <= BACKGROUND_CAPTURE_FRAMES) {
        if (!(level <= state->threshold.level && level <= MAX_LEVEL_THRESHOLD)) {
            state->background_samples = 0;
            state->learning_delay = 0;
        } else if (state->background_samples <= BACKGROUND_PEAK_FRAMES) {
            for (size_t i = 0; i < FP2_RADAR_FALL_ENERGY_BINS; ++i) {
                const float bin = frame->presence_bins[i];
                if (bin > state->calibration.bins[i] && bin < BIN_PEAK_LIMIT) {
                    state->calibration.bins[i] = level_sample(bin);
                }
            }
        }
        return;
    }

    state->motion = false;
    state->presence = false;
    state->background_samples = 0;
    state->learning_delay = 0;
    --state->background_rounds;
    for (size_t i = 0; i < FP2_RADAR_FALL_ENERGY_BINS; ++i) {
        const uint16_t peak = state->calibration.bins[i];
        const uint16_t previous = state->threshold.bins[i];
        const float weight = peak == 0 ? 1.0f : (previous > 0 && previous < 255 ? 0.5f : 0.0f);
        const float measured = i == 0 ? peak * 2.0f : peak + 15.0f;
        const uint16_t updated = (uint16_t)(weight * previous + (1.0 - weight) * measured);
        state->calibration.bins[i] = bin_threshold(i, updated);
        state->threshold.bins[i] = state->calibration.bins[i];
    }
}

static void track_continuous_presence(Fp2RadarFallPresence *state) {
    if (!state->presence_seen) {
        return;
    }
    if (state->presence) {
        if (state->absent_frames > 0 && state->absent_frames < 600) {
            background_rounds(state, 0);
            state->learning_delay = 0;
        }
        ++state->present_frames;
        state->absent_frames = 0;
    } else {
        state->present_frames = 0;
        ++state->absent_frames;
    }
    if (state->saved_valid && state->present_frames >= 18000 && state->present_frames % 600 == 0 &&
        state->saved_threshold.level > state->threshold.level) {
        state->previous_threshold = state->threshold;
        state->threshold = state->saved_threshold;
        state->saved_threshold_trial = 1;
        background_rounds(state, 1);
    }
    if (state->saved_threshold_trial != 0 &&
        (++state->saved_threshold_trial >= 600 || state->present_frames == 0)) {
        state->threshold = state->previous_threshold;
        state->saved_threshold_trial = 0;
        background_rounds(state, 0);
    }
}

void fp2_radar_fall_presence_init(Fp2RadarFallPresence *state,
                                 const Fp2RadarFallPresenceBaseline *saved) {
    memset(state, 0, sizeof(*state));
    if (saved != NULL) {
        for (size_t i = 0; i < FP2_RADAR_FALL_ENERGY_BINS; ++i) {
            state->threshold.bins[i] = saved->bins[i];
        }
        state->threshold.level = saved->level;
        state->saved_valid = true;
    } else {
        state->threshold.level = MIN_LEVEL_THRESHOLD;
        state->threshold.bins[0] = 80;
        for (size_t i = 1; i < FP2_RADAR_FALL_ENERGY_BINS; ++i) {
            state->threshold.bins[i] = 40;
        }
        background_rounds(state, 3);
    }
    state->saved_threshold = state->threshold;
    state->weak_limit = state->threshold.level > 20 ? 80 : 50;
}

bool fp2_radar_fall_presence_step(Fp2RadarFallPresence *state, const Fp2RadarFallFrameMessage *frame,
                                 bool calibrating, Fp2RadarFallPresenceBaseline *baseline) {
    if (frame->process_presence != 1) {
        return false;
    }
    bool learned = false;
    if (calibrating) {
        learned = learn_explicit_baseline(state, frame, baseline);
    } else {
        state->weak_limit = state->threshold.level > 20 ? 80 : 50;
        evaluate_presence(state, frame);
        update_ambient_threshold(state, frame->presence_level);
        learn_background_bins(state, frame);
    }
    track_continuous_presence(state);
    return learned;
}
