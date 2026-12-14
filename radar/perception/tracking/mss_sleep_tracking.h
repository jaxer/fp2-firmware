#ifndef FP2_RADAR_MSS_SLEEP_TRACKING_H
#define FP2_RADAR_MSS_SLEEP_TRACKING_H

#include "mss_sleep_features.h"
#include "radar_sleep_points.h"

enum {
    FP2_MSS_SLEEP_RANGE_HISTORY = 30,
    FP2_MSS_SLEEP_ABSENCE_HISTORY = 900,
};

typedef struct {
    uint32_t installation_orientation;
    uint32_t room_placement;
    uint32_t sleep_zone_mount;
    uint16_t width_centimeters;
    uint16_t length_centimeters;
} Fp2MssSleepBed;

static inline bool fp2_mss_sleep_reverse_bed_x(const Fp2MssSleepBed *bed) {
    return bed->installation_orientation == 1 ||
           (bed->installation_orientation == 2 && (bed->room_placement == 4 || bed->room_placement == 7));
}

// Test a target or return in the bed coordinate frame. The ordinary
// tracking check uses 0.25 m lateral padding and no additional length.
bool fp2_mss_sleep_inside_bed(const Fp2MssSleepBed *bed, float x, float y,
                              float lateral_padding, float length_padding);

typedef Fp2RadarSleepPolarPoint Fp2MssSleepPolarPoint;
typedef Fp2RadarSleepPointQuality Fp2MssSleepPointQuality;

typedef struct {
    float x;
    float y;
    int16_t snr;
} Fp2MssSleepPointPeak;

typedef struct {
    Fp2MssSleepTargetFeatures features;
    uint32_t near_points;
    uint32_t inside_points;
    uint32_t outside_points;
    Fp2MssSleepPointPeak strongest_near;
    Fp2MssSleepPointPeak strongest_inside;
} Fp2MssSleepTargetEvidence;

// Reduce the current polar cloud around the retained tracker target. The side
// information has already been scaled by the ARM DPM result receiver.
Fp2MssSleepTargetEvidence fp2_mss_sleep_target_evidence(const Fp2MssSleepBed *bed,
                                                       const Fp2MssSleepPolarPoint *points,
                                                       const Fp2MssSleepPointQuality *quality, size_t count,
                                                       uint32_t frame_number, float target_x, float target_y,
                                                       float near_half_width, float near_half_depth);

// The tracker is rerun for a sufficiently populated cloud in the fixed area
// around the retained target.
bool fp2_mss_sleep_refresh_target(const Fp2MssSleepTargetEvidence *evidence);

typedef struct {
    Fp2MssSleepTargetFeatures features;
    uint32_t nearby_in_bed;
} Fp2MssSleepInitialEvidence;

typedef struct {
    uint32_t absence_frames;
    uint32_t peak_inside_points;
    uint32_t last_absence_frames;
    uint32_t target_frames;
    uint32_t acquired;
    uint32_t acquired_frames;
    uint32_t acquired_near_frames;
    uint32_t acquired_peak_points;
    uint32_t departure_evidence;
    uint8_t absence[FP2_MSS_SLEEP_ABSENCE_HISTORY];
    uint8_t presence;
    uint8_t tracker_locked;
    uint8_t acquire_pending;
    uint8_t previous_presence;
    uint8_t bed_status;
    float near_half_width;
    float near_half_depth;
} Fp2MssSleepPresence;

void fp2_mss_sleep_presence_init(Fp2MssSleepPresence *state);

// Measure an unlocked tracker candidate. The point counts and SNR sum include
// all one-meter neighbors. Acquisition separately uses neighbors in the bed.
Fp2MssSleepInitialEvidence fp2_mss_sleep_initial_evidence(const Fp2MssSleepBed *bed,
                                                         const Fp2MssSleepPolarPoint *points,
                                                         const Fp2MssSleepPointQuality *quality, size_t count,
                                                         uint32_t frame_number, float target_x, float target_y);
void fp2_mss_sleep_acquire_target(Fp2MssSleepPresence *state, const Fp2MssSleepBed *bed,
                                  const Fp2MssSleepInitialEvidence *evidence, bool has_target);

typedef struct {
    float x;
    float y;
    bool inside_tracking_area;
    bool refresh_requested;
} Fp2MssSleepRetainedTrack;

// Recenter a retained target on a strong return and update the dwell counters.
// The position-stable input is the 0.5 m test over the prior positions.
Fp2MssSleepRetainedTrack fp2_mss_sleep_update_retained(Fp2MssSleepPresence *state,
                                                     const Fp2MssSleepTargetEvidence *evidence,
                                                     bool position_stable);

// Apply after refreshing an existing target with the tracker. Weak point
// support holds the previous coordinates when the new target jumps too far.
void fp2_mss_sleep_limit_tracker_jump(const Fp2MssSleepTargetEvidence *evidence, float previous_x,
                                      float previous_y, float *candidate_x, float *candidate_y);

// Update the bed status after the retained target's exit evidence has been
// updated, then combine the DSS area detector's result with the tracker lock.
void fp2_mss_sleep_update_bed(Fp2MssSleepPresence *state, const Fp2MssSleepBed *bed,
                              float target_x, float target_y, uint8_t reporting_mode);
bool fp2_mss_sleep_update_area_presence(Fp2MssSleepPresence *state, uint8_t area_presence);

// Call after bed status for the current target. The tracking-area flag is from
// update_retained, which evaluates the position before any tracker refresh.
void fp2_mss_sleep_update_tracking_timeout(Fp2MssSleepPresence *state, const Fp2MssSleepBed *bed,
                                           float target_x, float target_y, uint8_t reporting_mode,
                                           bool inside_tracking_area);

typedef struct {
    float distances[FP2_MSS_SLEEP_RANGE_HISTORY];
    float stable_distance;
    uint8_t next;
} Fp2MssSleepRangeHistory;

// Observe the target's horizontal range. A true return supplies a range that
// can be written to the DSS feedback target with its X, Z and bin flags cleared.
// Zero-initialize the history before processing the first target.
bool fp2_mss_sleep_observe_range(Fp2MssSleepRangeHistory *history, float target_x, float target_y,
                                 float *distance);

#endif
