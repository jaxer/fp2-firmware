#include "mss_sleep_classifier.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

_Static_assert(offsetof(Fp2MssSleepClassifier, output) == 0xb0, "sleep classifier output offset");
_Static_assert(offsetof(Fp2MssSleepClassifier, epoch_motion) == 0x14c, "sleep classifier epoch offset");
_Static_assert(offsetof(Fp2MssSleepClassifier, stage_variations) == 0x764, "sleep classifier history offset");
_Static_assert(sizeof(Fp2MssSleepClassifier) == 0x8cc, "sleep classifier state size");

void fp2_mss_sleep_classifier_init(Fp2MssSleepClassifier *state) {
    memset(state, 0, sizeof(*state));
    state->previous_epoch_stage = state->latest_epoch_stage = state->stage_candidate = state->stable_stage = 2;
    state->quiet_limit = 5;
    state->motion_limit = 3;
    state->threshold_seed = 1;
    state->output = (Fp2MssSleepClassification){.count = 1, .motion = 3, .stage = 2};
}

static int32_t next_threshold(Fp2MssSleepClassifier *state, int32_t base) {
    state->threshold_seed = state->threshold_seed * UINT32_C(1664525) + UINT32_C(1013904223);
    return base + (int32_t)(state->threshold_seed % 6);
}

void fp2_mss_sleep_classifier_reset(Fp2MssSleepClassifier *state) {
    const size_t arrays = offsetof(Fp2MssSleepClassifier, reserved_bc);
    memset((unsigned char *)state + arrays, 0, sizeof(*state) - arrays);
    state->window_mean_breath = state->window_mean_motion = 0.0f;
    state->epoch_mean_breath = state->epoch_breath_deviation = 0.0f;
    state->frame_count = state->window_count = state->motion_window_count = 0;
    state->previous_epoch_stage = state->stage_candidate = 2;
    state->reserved_30 = state->deep_detected = state->reserved_40 = 0;
    state->quiet_epochs = state->motion_epochs = 0;
    state->release_stage_lock = 0;
    state->classification_epochs = 0;
    state->stage_hold_limit = 5;
    state->adjusting_quiet_limit = state->deep_seen = 0;
    state->variation_history_count = state->baseline_epochs = 0;
    state->stage3_variation = state->baseline_variation = 1.3f;
    state->other_stage_variation = 1.4f;
    state->stage_variation_retention = state->baseline_retention = 0.7f;
    state->baseline_breath = 18.0f;
    state->sleep_epochs = state->stage3_epochs = state->stage5_epochs = 0;
    state->stage3_percent_limit = next_threshold(state, 20);
    state->stage5_percent_limit = next_threshold(state, 15);
    state->block_stage3 = state->block_stage5 = 0;
    state->output = (Fp2MssSleepClassification){.motion = 3, .stage = 2};
}

void fp2_mss_sleep_classifier_presence(Fp2MssSleepClassifier *state, uint32_t presence) {
    if (presence == 0) {
        if (state->previous_presence == 1) {
            state->adjusting_quiet_limit = 1;
            state->quiet_limit = 1;
            state->quiet_adjustment_frames = 0;
        }
        if (state->adjusting_quiet_limit == 1) {
            if (state->deep_seen != 1 || state->quiet_adjustment_frames >= 4500) {
                state->adjusting_quiet_limit = 0;
                state->quiet_adjustment_frames = 0;
                state->quiet_limit = 5;
            } else {
                ++state->quiet_adjustment_frames;
                state->quiet_limit = state->quiet_adjustment_frames / 900 + 1;
                if (state->quiet_adjustment_frames == 4500) {
                    state->quiet_limit = 5;
                }
            }
        }
    }
    state->previous_presence = presence;
}

static float mean(const float *values, unsigned count) {
    float sum = 0.0f;
    for (unsigned i = 0; i < count; ++i) {
        sum += values[i];
    }
    return sum / (float)count;
}

static float positive_mean(const float *values, unsigned count, int32_t *used) {
    float sum = 0.0f;
    *used = 0;
    for (unsigned i = 0; i < count; ++i) {
        if (values[i] > 0.0f) {
            sum += values[i];
            ++*used;
        }
    }
    return *used ? sum / (float)*used : 0.0f;
}

static float deviation(const float *values, unsigned count, float average) {
    float squared = 0.0f;
    for (unsigned i = 0; i < count; ++i) {
        const float delta = values[i] - average;
        squared += delta * delta;
    }
    return sqrtf(squared / (float)count);
}

static int32_t motion_level(float mean_points) {
    if (mean_points <= 3.0f) {
        return 0;
    }
    if (mean_points <= 20.0f) {
        return 1;
    }
    return mean_points <= 40.0f ? 3 : 5;
}

static void report_recent_motion(Fp2MssSleepClassifier *state) {
    if (state->motion_window_count % 6 == 0) {
        return;
    }
    uint32_t count = 0;
    uint32_t strongest = 0;
    for (int32_t index = state->motion_window_count - 6; index < state->motion_window_count; ++index) {
        uint32_t level;
        // The native six-window lookback starts in the end of the breath array
        // during the first five windows of an epoch.
        if (index < 0) {
            memcpy(&level, &state->window_breath[FP2_MSS_SLEEP_CLASSIFIER_WINDOW + index], sizeof(level));
        } else {
            level = (uint32_t)state->epoch_motion[index];
        }
        if (level == 1 || level == 3 || level == 5) {
            ++count;
            if (level > strongest) {
                strongest = level;
            }
        }
    }
    state->output.count = count;
    state->output.motion = strongest;
}

static void update_stage_variations(Fp2MssSleepClassifier *state, float variation) {
    const int32_t slot = state->variation_history_count;
    if (slot < FP2_MSS_SLEEP_CLASSIFIER_HISTORY) {
        state->previous_stages[slot] = state->previous_epoch_stage;
        state->stage_variations[slot] = variation;
        ++state->variation_history_count;
        return;
    }

    float stage3_sum = 0.0f;
    float other_sum = 0.0f;
    unsigned stage3_count = 0;
    unsigned other_count = 0;
    for (unsigned i = 0; i < FP2_MSS_SLEEP_CLASSIFIER_HISTORY; ++i) {
        if (state->previous_stages[i] == 3) {
            stage3_sum += state->stage_variations[i];
            ++stage3_count;
        } else {
            other_sum += state->stage_variations[i];
            ++other_count;
        }
    }
    const float keep = state->stage_variation_retention;
    if (other_count != 0) {
        state->other_stage_variation = (other_sum / (float)other_count) * (1.0f - keep) +
                                       keep * state->other_stage_variation;
    }
    if (stage3_count != 0) {
        state->stage3_variation = (stage3_sum / (float)stage3_count) * (1.0f - keep) + keep * state->stage3_variation;
    }
    state->variation_history_count = 0;
}

static int32_t select_stage(Fp2MssSleepClassifier *state) {
    int32_t motion = 0;
    for (unsigned i = 0; i < FP2_MSS_SLEEP_CLASSIFIER_EPOCH; ++i) {
        const int32_t level = state->epoch_motion[i];
        motion += (level == 5) * 3 + (level == 3) * 2 + (level == 1);
    }
    if (state->previous_epoch_stage == 2) {
        if (motion < 5 && ++state->quiet_epochs >= state->quiet_limit) {
            state->quiet_epochs = 0;
            return state->stage_candidate = 4;
        }
        if (motion >= 5) {
            state->quiet_epochs = 0;
        }
        return state->stage_candidate = 2;
    }

    if ((state->motion_epochs == 0 && motion > 50) || (state->motion_epochs > 0 && motion >= 26)) {
        if (++state->motion_epochs < state->motion_limit) {
            return state->stage_candidate = state->previous_epoch_stage;
        }
        state->motion_epochs = state->classification_epochs = state->baseline_epochs = state->variation_history_count = 0;
        return state->stage_candidate = 2;
    }

    state->motion_epochs = 0;
    state->quiet_limit = 1;
    const unsigned history = FP2_MSS_SLEEP_CLASSIFIER_HISTORY;
    memmove(state->breath_means, state->breath_means + 1, (history - 1) * sizeof(float));
    memmove(state->breath_deviations, state->breath_deviations + 1, (history - 1) * sizeof(float));
    state->breath_means[history - 1] = state->epoch_mean_breath;
    state->breath_deviations[history - 1] = state->epoch_breath_deviation;
    ++state->baseline_epochs;

    float breath = state->epoch_mean_breath;
    float variation = state->epoch_breath_deviation;
    int32_t used;
    if (state->baseline_epochs >= 10) {
        breath = positive_mean(state->breath_means + history - 10, 10, &used);
        variation = positive_mean(state->breath_deviations + history - 10, 10, &used);
    }
    if (state->baseline_epochs % FP2_MSS_SLEEP_CLASSIFIER_HISTORY == 0) {
        const float keep = state->baseline_retention;
        const float mean_breath = positive_mean(state->breath_means, history, &used);
        const float mean_variation = positive_mean(state->breath_deviations, history, &used);
        state->baseline_breath = mean_breath * (1.0f - keep) + keep * state->baseline_breath;
        state->baseline_variation = mean_variation * (1.0f - keep) + keep * state->baseline_variation;
    }
    if (state->baseline_epochs >= FP2_MSS_SLEEP_CLASSIFIER_HISTORY) {
        update_stage_variations(state, variation);
    }

    if (++state->classification_epochs < 10) {
        return state->stage_candidate;
    }
    if (breath > state->baseline_breath && variation > state->other_stage_variation &&
        variation > state->baseline_variation && state->block_stage3 == 0) {
        return state->stage_candidate = 3;
    }
    if ((double)breath < (double)state->baseline_breath + 1.4 && variation < state->stage3_variation &&
        variation < state->baseline_variation && state->block_stage5 == 0) {
        state->deep_detected = state->deep_seen = 1;
        return state->stage_candidate = 5;
    }
    return state->stage_candidate = 4;
}

static int32_t round_percent(int32_t count, int32_t total) {
    const float percent = ((float)count / (float)total) * 100.0f;
    return (int32_t)((double)percent + 0.5);
}

static void finish_epoch(Fp2MssSleepClassifier *state) {
    state->epoch_mean_breath = mean(state->epoch_breath, FP2_MSS_SLEEP_CLASSIFIER_EPOCH);
    state->epoch_breath_deviation = deviation(state->epoch_breath, FP2_MSS_SLEEP_CLASSIFIER_EPOCH,
                                              state->epoch_mean_breath);
    int32_t stage = select_stage(state);
    state->latest_epoch_stage = state->previous_epoch_stage = stage;
    state->window_count = state->motion_window_count = 0;
    if (stage == 2 || state->release_stage_lock != 0) {
        state->stage_age = 0;
        state->stable_stage = 4;
    } else if (state->stage_hold_limit > state->stage_age) {
        ++state->stage_age;
        if (stage == state->stable_stage) {
            ++state->stage_hold_limit;
        }
        stage = state->stable_stage;
    } else if (stage == state->stable_stage) {
        ++state->stage_hold_limit;
    } else {
        state->stage_age = 0;
        state->stage_hold_limit = stage == 3 ? 8 : 5;
        state->stable_stage = stage;
    }
    state->release_stage_lock = 0;
    state->output.stage = (uint32_t)stage;
    if (stage > 2) {
        ++state->sleep_epochs;
        state->stage3_epochs += stage == 3;
        state->stage5_epochs += stage == 5;
        if (state->stage3_epochs > 74) {
            state->block_stage3 = round_percent(state->stage3_epochs, state->sleep_epochs) >= state->stage3_percent_limit;
        }
        if (state->stage5_epochs > 44) {
            state->block_stage5 = round_percent(state->stage5_epochs, state->sleep_epochs) >= state->stage5_percent_limit;
        }
    }
}

Fp2MssSleepClassification fp2_mss_sleep_classify(Fp2MssSleepClassifier *state,
                                                uint8_t dynamic_points, float breath_rate) {
    if (state->frame_count < FP2_MSS_SLEEP_CLASSIFIER_WINDOW) {
        const int32_t frame = state->frame_count++;
        state->window_motion[frame] = (float)dynamic_points;
        state->window_breath[frame] = breath_rate;
        if (breath_rate == 0.0f) {
            state->window_breath[frame] = frame == 0 ? state->window_mean_breath : state->window_breath[frame - 1];
        }
    }
    if (state->frame_count == FP2_MSS_SLEEP_CLASSIFIER_WINDOW) {
        state->window_mean_breath = mean(state->window_breath, FP2_MSS_SLEEP_CLASSIFIER_WINDOW);
        state->window_mean_motion = positive_mean(state->window_motion, FP2_MSS_SLEEP_CLASSIFIER_WINDOW,
                                                  &state->moving_frames);
        state->last_window_motion = motion_level(state->window_mean_motion);
        if (state->window_count < FP2_MSS_SLEEP_CLASSIFIER_EPOCH) {
            state->epoch_motion[state->window_count] = state->last_window_motion;
            state->epoch_breath[state->window_count] = state->window_mean_breath;
            ++state->motion_window_count;
            report_recent_motion(state);
            ++state->window_count;
            state->frame_count = 0;
        }
    }
    if (state->window_count == FP2_MSS_SLEEP_CLASSIFIER_EPOCH) {
        finish_epoch(state);
    }
    return state->output;
}
