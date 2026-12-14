#ifndef FP2_RADAR_MSS_SLEEP_FEATURES_H
#define FP2_RADAR_MSS_SLEEP_FEATURES_H

#include "mss_sleep.h"
#include "mss_sleep_classifier.h"

typedef struct {
    uint32_t frame_number;
    uint32_t dynamic_points;
    uint32_t static_points;
    float snr_sum;
    float x;
    float y;
} Fp2MssSleepTargetFeatures;

typedef struct {
    uint32_t frame_number;
    uint8_t dynamic_points;
    uint8_t static_points;
    uint8_t reserved_counts[2];
    float snr_sum;
    uint8_t range_bin;
    uint8_t reserved_range[3];
    float x;
    float y;
    float heart_rate;
    float breath_rate;
    float heart_deviation;
    float breath_deviation;
} Fp2MssSleepFeatures;

// Form the classifier record from the selected target, its nearby points,
// and the DSS vital result. Cached rates are the last nonzero report bytes
// promoted to float, with zero used before the first report.
Fp2MssSleepFeatures fp2_mss_sleep_make_features(const Fp2MssSleepTargetFeatures *target,
                                               const Fp2MssSleepDspVitals *vitals, uint8_t presence,
                                               float cached_heart_rate, float cached_breath_rate);

// Call once for each feature record. Advance the classifier after presence
// has stabilized, or reset it when the occupied state is entered.
Fp2MssSleepClassification fp2_mss_sleep_classify_features(Fp2MssSleepClassifier *state,
                                                         const Fp2MssSleepFeatures *features,
                                                         uint8_t previous_presence, uint8_t presence);

enum { FP2_MSS_SLEEP_POSITION_HISTORY = 30 };

typedef struct {
    Fp2MssSleepClassifier classifier;
    Fp2MssSleepBreathHistory breath_history;
    Fp2MssSleepReportState reports;
    Fp2MssSleepVitals last_vitals;
    float position_x[FP2_MSS_SLEEP_POSITION_HISTORY];
    float position_y[FP2_MSS_SLEEP_POSITION_HISTORY];
    float cached_heart_rate;
    float cached_breath_rate;
    float dsp_measurement_gate;
    float dsp_sleep_stage;
    uint32_t outside_bed_frames;
    uint8_t next_position;
    uint8_t previous_presence;
    uint8_t unstable_rate;
} Fp2MssSleepProcessState;

typedef struct {
    Fp2MssSleepTargetFeatures target;
    bool presence;
    uint8_t in_bed;           // Bed entry/exit status for the host report.
    bool inside_padded_bed;   // Instantaneous target check with 0.25 m lateral padding.
} Fp2MssSleepProcessFrame;

void fp2_mss_sleep_process_init(Fp2MssSleepProcessState *state);

// Check every populated position against the centroid of the 30-frame
// history. The tracker uses 0.5 m and the vital confidence gate uses 0.2 m.
bool fp2_mss_sleep_positions_stable(const Fp2MssSleepProcessState *state, float radius);

// The caller supplies the target selected by the ARM tracker, the near-target
// point statistics, and the two bed checks. Pass the third DPM result buffer
// before releasing the DSP frame. Its rates are retained before any report-only
// changes. The scheduler calls emit for each host command in native order.
bool fp2_mss_sleep_process_frame(Fp2MssSleepProcessState *state,
                                 const Fp2MssSleepReportSettings *settings,
                                 const Fp2MssSleepProcessFrame *frame,
                                 const void *dsp_vitals, size_t size,
                                 Fp2MssSleepReportEmit emit, void *context);

#endif
