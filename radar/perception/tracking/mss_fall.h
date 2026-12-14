#ifndef FP2_RADAR_MSS_FALL_H
#define FP2_RADAR_MSS_FALL_H

#include "radar.h"

enum {
    FP2_RADAR_FALL_WINDOW = 5,
    FP2_RADAR_FALL_POINTS = 30,
    FP2_RADAR_FALL_DSP_HISTORY = 600,
    FP2_RADAR_FALL_TRACK_STARTUP = 10,
};

typedef enum {
    FP2_RADAR_FALL_WINDOW_INCOMPLETE = -1,
    FP2_RADAR_FALL_ABOVE_BED = 0,
    FP2_RADAR_FALL_AT_OR_BELOW_BED = 1,
} Fp2RadarFallHeight;

typedef struct {
    uint32_t kind;
    float range;
} Fp2RadarFallPoint;

typedef struct {
    Fp2RadarCartesianPoint cartesian;
    Fp2RadarPoint polar;
    uint32_t kind;
} Fp2RadarFallCandidate;

// Project a fall-mode DSS cloud into ceiling-mounted coordinates. The input
// puts dynamic points first and the output has room for count candidates.
size_t fp2_radar_fall_project_points(Fp2RadarFallCandidate *output,
                                     const Fp2RadarPoint *points, size_t count,
                                     size_t dynamic_count, float minimum_vertical_range);

typedef struct {
    float predicted_x;
    float predicted_y;
    float last_x;
    float last_y;
    uint8_t id;
    bool used_last_position;
} Fp2RadarFallTrackGate;

typedef struct {
    float distance_squared;
    uint8_t owner;
    bool reassigned;
} Fp2RadarFallAssignment;

// Associate the projected candidates in active-track order. The per-point
// reassignment flags retain their backing-slot values until a primary match
// writes them. Initialize the assignment storage before the first frame.
void fp2_radar_fall_associate(Fp2RadarFallAssignment *assignments,
                              const Fp2RadarFallCandidate *candidates, size_t count,
                              Fp2RadarFallTrackGate *tracks, size_t track_count,
                              float match_radius, float reserve_radius);

typedef struct {
    Fp2RadarCorrection estimate;
    Fp2RadarMatrix innovation_covariance;
    Fp2RadarMatrix innovation_inverse;
    float predicted[FP2_RADAR_TRACK_DIMENSIONS];
    float last[FP2_RADAR_TRACK_DIMENSIONS];
    float measurement[FP2_RADAR_TRACK_DIMENSIONS];
    uint64_t age;
    uint32_t missed;
    uint32_t moving_updates;
    float vertical_range;
    float position_range;
    float measured_speed;
    float measurement_strength;
    uint16_t dynamic_points;
    uint16_t static_points;
    bool observation_missing;
} Fp2RadarFallFilter;

// Predict before association. A false result retires the track from the active list.
bool fp2_radar_fall_predict(const Fp2RadarMotionModel *model, Fp2RadarFallFilter *track);

// Correct using the associated points in projection order, with dynamic points
// first. Return the number of assigned indices, ordered for fall-point selection.
size_t fp2_radar_fall_update_track(const Fp2RadarMotionModel *model, Fp2RadarFallFilter *track,
                                    const Fp2RadarFallCandidate *candidates,
                                    const Fp2RadarFallAssignment *assignments, size_t count,
                                    uint8_t id, uint16_t indices[FP2_RADAR_FRAME_POINTS]);

typedef struct {
    float position[FP2_RADAR_FALL_TRACK_STARTUP][3];
    float report_x;
    float report_y;
    bool confirmed;
} Fp2RadarFallTrackStartup;

// Clear the startup history when allocating a track and record the birth
// position and subsequent corrections. The tracking-motion input gates confirmation.
void fp2_radar_fall_confirm_track(Fp2RadarFallTrackStartup *startup, const Fp2RadarFallFilter *track,
                                  bool tracking_motion);

// Ordinary retirement rule for the single slot in the fall application.
bool fp2_radar_fall_track_expired(const Fp2RadarFallTrackStartup *startup, const Fp2RadarFallFilter *track);

// Seed an available slot from an unassigned cluster. Return the number of
// cluster indices, ordered for fall-point selection, or zero when no cluster qualifies.
size_t fp2_radar_fall_allocate_track(const Fp2RadarMatrix *initial_covariance,
                                      Fp2RadarFallFilter *track, Fp2RadarFallTrackStartup *startup,
                                      const Fp2RadarFallCandidate *candidates,
                                      const Fp2RadarFallAssignment *assignments, size_t count,
                                      uint16_t indices[FP2_RADAR_FRAME_POINTS]);

// Select fall-window observations from the track's ordered candidate indices.
// The classifier uses separate counts for selected and originally assigned points.
size_t fp2_radar_fall_select_points(Fp2RadarFallPoint output[FP2_RADAR_FALL_POINTS],
                                    const Fp2RadarFallCandidate *candidates, size_t candidate_count,
                                    const uint16_t *indices, size_t assigned_count,
                                    float installation_height);

typedef struct {
    float installation_height;
    uint16_t bed_height_cm;
    uint16_t calibration_samples;
} Fp2RadarFallCalibration;

typedef struct {
    float minimum_range;
    float maximum_range;
    float representative_range;
    uint32_t original_count;
    uint32_t count;
    Fp2RadarFallPoint points[FP2_RADAR_FALL_POINTS];
    float ordered_ranges[FP2_RADAR_FALL_POINTS];
} Fp2RadarFallFrame;

typedef struct {
    float maximum_range;
    float minimum_range;
    float mean_minimum_range;
    float mean_three_nearest;
    float moving_mean_range;
    float static_mean_range;
    float mean_range;
    float far_point_mean_range;
    float positive_mean_range;
    float positive_range_variance;
} Fp2RadarFallFeatures;

typedef struct {
    Fp2RadarFallFrame frames[FP2_RADAR_FALL_WINDOW];
    Fp2RadarFallFeatures features;
    int32_t frame_index;
    int32_t height;
    bool moving_points_low;
    bool below_bed_margin;
    uint32_t empty_frames;
    uint32_t point_count;
    uint32_t original_count;
} Fp2RadarFallWindow;

void fp2_radar_fall_window_init(Fp2RadarFallWindow *window);

// Consume the ordered points already selected for the fall detector. The height
// result becomes available after five populated frames. Empty frames retain
// the history for up to two frames.
Fp2RadarFallHeight fp2_radar_fall_window_push(Fp2RadarFallWindow *window,
                                             const Fp2RadarFallCalibration *calibration,
                                             const Fp2RadarFallPoint *points,
                                             size_t count, uint32_t original_count);

typedef enum {
    FP2_RADAR_FALL_CLEAR = 0,
    FP2_RADAR_FALL_CONFIRMED = 1,
    FP2_RADAR_FALL_SUSPECTED = 2,
} Fp2RadarFallStatus;

typedef struct {
    Fp2RadarTrack target;
    uint32_t age;
    float vertical_range;
    uint8_t alarm;
    uint8_t track_id;
    // A held report reuses the last record after host zone adjustment.
    bool held;
    // Fresh fall records leave the native zone-edge flag clear.
    bool edge_adjustment;
} Fp2RadarFallReport;

typedef struct {
    Fp2RadarFallReport report;
    bool presence_held;
    bool classifier_initialized;
    bool has_report;
} Fp2RadarFallReportState;

typedef enum {
    FP2_RADAR_FALL_REPORT_EMPTY,
    FP2_RADAR_FALL_REPORT_TARGET,
    FP2_RADAR_FALL_REPORT_RELEASE_TRACK,
} Fp2RadarFallReportResult;

// Select the mode 8 track record. A null track means the slot is empty.
// RELEASE_TRACK clears the remaining active slot and the caller's presence state.
Fp2RadarFallReportResult fp2_radar_fall_report(Fp2RadarFallReportState *state,
    Fp2RadarFallTrackStartup *startup, const Fp2RadarFallFilter *track, uint8_t track_id,
    Fp2RadarFallStatus alarm, bool dsp_presence, uint32_t mount, const uint8_t *room_mask);

typedef struct {
    float dsp_samples[FP2_RADAR_FALL_DSP_HISTORY];
    float raw_dsp_score;
    float peak_dsp_score;
    float dsp_weight;
    float last_dsp_weight;
    float point_weight;
    float score;
    float suspect_score;
    float dsp_threshold;
    float delay_weight;
    uint32_t delay_seconds;
    uint32_t dsp_sample_count;
    unsigned status;
    bool dsp_credible;
    bool check_dsp_background;
    bool dsp_triggered;
} Fp2RadarFallDecision;

void fp2_radar_fall_decision_init(Fp2RadarFallDecision *decision, uint32_t sensitivity,
                                 uint16_t delay_seconds);

// Score received from the DSP before the corresponding ARM point-cloud pass.
void fp2_radar_fall_dsp_sample(Fp2RadarFallDecision *decision, float score);

// Call after pushing a point frame and pass its returned height. An incomplete
// window leaves both scores alone but can still evaluate their state thresholds.
Fp2RadarFallStatus fp2_radar_fall_decide(Fp2RadarFallDecision *decision,
                                        const Fp2RadarFallWindow *window, Fp2RadarFallHeight height);

typedef struct {
    Fp2RadarFallCalibration calibration;
    uint32_t sensitivity;
    uint16_t delay_seconds;
    uint32_t mount;
    const uint8_t *room_mask;
} Fp2RadarFallFrameConfig;

typedef struct {
    float fall_score;
    uint8_t process_on;
    bool motion;
    bool presence;
    uint8_t reported_alarm;
} Fp2RadarFallSignals;

typedef struct {
    Fp2RadarMotionModel model;
    Fp2RadarMatrix initial_covariance;
    Fp2RadarFallFilter filter;
    Fp2RadarFallTrackStartup startup;
    Fp2RadarFallWindow window;
    Fp2RadarFallDecision decision;
    Fp2RadarFallReportState output;
    Fp2RadarFallCandidate candidates[FP2_RADAR_FRAME_POINTS];
    Fp2RadarFallAssignment assignments[FP2_RADAR_FRAME_POINTS];
    uint16_t indices[FP2_RADAR_FRAME_POINTS];
    uint16_t retained_presence_frames;
    uint8_t track_id;
    uint8_t next_id;
    bool active;
} Fp2RadarFallTracker;

void fp2_radar_fall_tracker_init(Fp2RadarFallTracker *tracker, float frame_seconds,
                                 const Fp2RadarFallFrameConfig *config);

// Advance one fall-mode point-cloud pass. The signals combine the
// decoded DSP score with the presence task outputs and last published alarm.
// For TARGET, the selected record is in tracker->output.report.
Fp2RadarFallReportResult fp2_radar_fall_process_frame(Fp2RadarFallTracker *tracker,
    const Fp2RadarFallFrameConfig *config, const Fp2RadarFallSignals *signals,
    const Fp2RadarFrameDescriptor *cloud, const Fp2RadarPoint *points);

#endif
