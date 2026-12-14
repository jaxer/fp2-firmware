#ifndef FP2_RADAR_MSS_SLEEP_CLASSIFIER_H
#define FP2_RADAR_MSS_SLEEP_CLASSIFIER_H

#include <stdint.h>

enum {
    FP2_MSS_SLEEP_CLASSIFIER_WINDOW = 15,
    FP2_MSS_SLEEP_CLASSIFIER_EPOCH = 60,
    FP2_MSS_SLEEP_CLASSIFIER_HISTORY = 90,
};

typedef struct {
    uint32_t count;
    uint32_t motion;
    uint32_t stage;
} Fp2MssSleepClassification;

typedef struct {
    float window_mean_breath;
    float window_mean_motion;
    float epoch_mean_breath;
    float epoch_breath_deviation;
    int32_t frame_count;
    int32_t window_count;
    int32_t motion_window_count;
    int32_t previous_epoch_stage;
    int32_t latest_epoch_stage;
    int32_t stage_candidate;
    int32_t stable_stage;
    int32_t stage_age;
    uint32_t reserved_30;
    int32_t last_window_motion;
    int32_t moving_frames;
    uint32_t deep_detected;
    uint32_t reserved_40;
    int32_t quiet_epochs;
    int32_t motion_epochs;
    uint32_t release_stage_lock;
    int32_t quiet_limit;
    int32_t motion_limit;
    int32_t classification_epochs;
    int32_t stage_hold_limit;
    uint32_t adjusting_quiet_limit;
    uint32_t deep_seen;
    int32_t variation_history_count;
    int32_t baseline_epochs;
    float stage3_variation;
    float other_stage_variation;
    float stage_variation_retention;
    float baseline_breath;
    float baseline_variation;
    float baseline_retention;
    int32_t sleep_epochs;
    int32_t stage3_epochs;
    int32_t stage5_epochs;
    int32_t stage3_percent_limit;
    int32_t stage5_percent_limit;
    uint32_t block_stage3;
    uint32_t block_stage5;
    uint32_t threshold_seed;
    uint32_t previous_presence;
    int32_t quiet_adjustment_frames;
    Fp2MssSleepClassification output;
    uint32_t reserved_bc[6];
    float window_motion[FP2_MSS_SLEEP_CLASSIFIER_WINDOW];
    float window_breath[FP2_MSS_SLEEP_CLASSIFIER_WINDOW];
    int32_t epoch_motion[FP2_MSS_SLEEP_CLASSIFIER_EPOCH];
    float epoch_breath[FP2_MSS_SLEEP_CLASSIFIER_EPOCH];
    int32_t previous_stages[FP2_MSS_SLEEP_CLASSIFIER_HISTORY];
    float breath_means[FP2_MSS_SLEEP_CLASSIFIER_HISTORY];
    float breath_deviations[FP2_MSS_SLEEP_CLASSIFIER_HISTORY];
    float stage_variations[FP2_MSS_SLEEP_CLASSIFIER_HISTORY];
} Fp2MssSleepClassifier;

// Boot initializer and in-session reset are distinct. The reset retains the
// learned quiet limit, presence timer, and threshold generator state.
void fp2_mss_sleep_classifier_init(Fp2MssSleepClassifier *state);
void fp2_mss_sleep_classifier_reset(Fp2MssSleepClassifier *state);

// The feature producer updates presence each frame. It invokes the classifier
// for the eligible stable-target frames and can reset it on target acquisition.
void fp2_mss_sleep_classifier_presence(Fp2MssSleepClassifier *state, uint32_t presence);
Fp2MssSleepClassification fp2_mss_sleep_classify(Fp2MssSleepClassifier *state,
                                                uint8_t dynamic_points, float breath_rate);

#endif
