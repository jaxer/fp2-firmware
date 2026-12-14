#include "mss_sleep_features.h"

#include <string.h>

_Static_assert(offsetof(Fp2MssSleepFeatures, dynamic_points) == 4, "sleep point count offset");
_Static_assert(offsetof(Fp2MssSleepFeatures, range_bin) == 12, "sleep range offset");
_Static_assert(offsetof(Fp2MssSleepFeatures, breath_rate) == 28, "sleep breath rate offset");
_Static_assert(sizeof(Fp2MssSleepFeatures) == 40, "sleep feature record size");

Fp2MssSleepFeatures fp2_mss_sleep_make_features(const Fp2MssSleepTargetFeatures *target,
                                               const Fp2MssSleepDspVitals *vitals, uint8_t presence,
                                               float cached_heart_rate, float cached_breath_rate) {
    const bool starting = target->frame_number <= 15;
    float heart = starting ? 70.0f : vitals->heart_rate;
    float breath = starting ? 15.0f : vitals->breath_rate;
    if (presence == 0 || heart < 36.0f || heart > 162.0f) {
        heart = cached_heart_rate;
    }
    if (breath != 0.0f && (presence == 0 || breath < 3.0f || breath > 36.0f)) {
        breath = cached_breath_rate;
    }

    return (Fp2MssSleepFeatures){
        .frame_number = target->frame_number,
        .dynamic_points = (uint8_t)target->dynamic_points,
        .static_points = (uint8_t)target->static_points,
        .snr_sum = target->snr_sum,
        .range_bin = (uint8_t)vitals->range_bin,
        .x = target->x,
        .y = target->y,
        .heart_rate = heart,
        .breath_rate = breath,
        .heart_deviation = vitals->heart_deviation,
        .breath_deviation = vitals->breath_deviation,
    };
}

Fp2MssSleepClassification fp2_mss_sleep_classify_features(Fp2MssSleepClassifier *state,
                                                         const Fp2MssSleepFeatures *features,
                                                         uint8_t previous_presence, uint8_t presence) {
    fp2_mss_sleep_classifier_presence(state, presence);
    if (presence != previous_presence) {
        if (presence == 1) {
            fp2_mss_sleep_classifier_reset(state);
        }
        return (Fp2MssSleepClassification){.count = 1, .motion = 3, .stage = presence == 1};
    }
    if (presence == 1) {
        return fp2_mss_sleep_classify(state, features->dynamic_points, features->breath_rate);
    }
    return (Fp2MssSleepClassification){0};
}

void fp2_mss_sleep_process_init(Fp2MssSleepProcessState *state) {
    memset(state, 0, sizeof(*state));
    fp2_mss_sleep_classifier_init(&state->classifier);
}

bool fp2_mss_sleep_positions_stable(const Fp2MssSleepProcessState *state, float radius) {
    float average_x = 0.0f;
    float average_y = 0.0f;
    unsigned seen = 0;
    for (unsigned i = 0; i < FP2_MSS_SLEEP_POSITION_HISTORY; ++i) {
        if (state->position_y[i] > 0.0f) {
            average_x += state->position_x[i];
            average_y += state->position_y[i];
            ++seen;
        }
    }
    if (seen != 0) {
        average_x /= (float)seen;
        average_y /= (float)seen;
    }
    for (unsigned i = 0; i < FP2_MSS_SLEEP_POSITION_HISTORY; ++i) {
        if (state->position_y[i] > 0.0f) {
            const float dx = average_x - state->position_x[i];
            const float dy = average_y - state->position_y[i];
            if (dy * dy + dx * dx > radius * radius) {
                return false;
            }
        }
    }
    return true;
}

static uint8_t rate_byte(float value) {
    if (!(value > 0.0f)) {
        return 0;
    }
    if (value >= 0x1p32f) {
        return UINT8_MAX;
    }
    return (uint8_t)(uint32_t)value;
}

static void reset_feature_history(Fp2MssSleepProcessState *state, const Fp2MssSleepFeatures *features) {
    memset(state->position_x, 0, sizeof(state->position_x));
    memset(state->position_y, 0, sizeof(state->position_y));
    state->position_x[0] = features->x;
    state->position_y[0] = features->y;
    state->next_position = 0;
    state->outside_bed_frames = 0;
    state->unstable_rate = 1;
    state->dsp_measurement_gate = 1.0f;
    state->dsp_sleep_stage = 0.0f;
    // The sample history resets after the current report rates have been
    // computed. The saved breath average carries across the transition.
    memset(state->breath_history.samples, 0, sizeof(state->breath_history.samples));
    state->breath_history.next = 0;
}

static void update_occupied_frame(Fp2MssSleepProcessState *state, const Fp2MssSleepFeatures *features,
                                  bool inside_padded_bed, Fp2MssSleepClassification *classification) {
    state->next_position = (state->next_position + 1) % FP2_MSS_SLEEP_POSITION_HISTORY;
    state->position_x[state->next_position] = features->x;
    state->position_y[state->next_position] = features->y;
    if (!inside_padded_bed) {
        if (++state->outside_bed_frames >= 24000) {
            *classification = (Fp2MssSleepClassification){.count = 1, .motion = 3, .stage = 2};
        }
        state->last_vitals.heart_rate = rate_byte(state->cached_heart_rate);
        state->last_vitals.breath_rate = rate_byte(state->cached_breath_rate);
        state->unstable_rate = 1;
    } else {
        state->outside_bed_frames = 0;
        if (fp2_mss_sleep_positions_stable(state, 0.2f)) {
            state->last_vitals.heart_confidence = rate_byte(features->heart_deviation);
            state->last_vitals.breath_confidence = rate_byte(features->breath_deviation);
        } else {
            state->last_vitals.heart_confidence = state->last_vitals.breath_confidence = 50;
            state->unstable_rate = 1;
        }
    }
    state->dsp_measurement_gate = state->unstable_rate == 1 ? 1.0f : 0.0f;
    state->dsp_sleep_stage = (float)classification->stage;
}

bool fp2_mss_sleep_process_frame(Fp2MssSleepProcessState *state,
                                 const Fp2MssSleepReportSettings *settings,
                                 const Fp2MssSleepProcessFrame *frame,
                                 const void *dsp_vitals, size_t size,
                                 Fp2MssSleepReportEmit emit, void *context) {
    Fp2MssSleepDspVitals decoded;
    if (!fp2_mss_sleep_decode_dsp_vitals(&decoded, dsp_vitals, size)) {
        return false;
    }

    const Fp2MssSleepFeatures features = fp2_mss_sleep_make_features(&frame->target, &decoded, frame->presence,
                                                                    state->cached_heart_rate, state->cached_breath_rate);
    state->last_vitals = fp2_mss_sleep_vitals(&state->breath_history, features.frame_number, features.range_bin,
                                           features.heart_rate, features.breath_rate, 0, 0, 0);
    Fp2MssSleepClassification classification = fp2_mss_sleep_classify_features(&state->classifier, &features,
                                                                                state->previous_presence, frame->presence);
    if (frame->presence != state->previous_presence) {
        reset_feature_history(state, &features);
    } else if (frame->presence) {
        update_occupied_frame(state, &features, frame->inside_padded_bed, &classification);
    }

    state->last_vitals.count = (uint8_t)classification.count;
    state->last_vitals.motion = (uint8_t)classification.motion;
    state->last_vitals.stage = (uint8_t)classification.stage;
    if (state->last_vitals.heart_rate != 0) {
        state->cached_heart_rate = (float)state->last_vitals.heart_rate;
    }
    if (state->last_vitals.breath_rate != 0) {
        state->cached_breath_rate = (float)state->last_vitals.breath_rate;
    }
    state->previous_presence = frame->presence;
    if (features.frame_number % 15 == 0) {
        state->unstable_rate = 0;
    }

    const Fp2MssSleepReportFrame report_frame = {
        .vitals = state->last_vitals,
        .target_x = features.x,
        .target_y = features.y,
        .target_id = features.range_bin,
        .in_bed = frame->in_bed,
        .target_present = frame->presence,
    };
    fp2_mss_sleep_report_frame(&state->reports, settings, &report_frame, emit, context);
    return true;
}
