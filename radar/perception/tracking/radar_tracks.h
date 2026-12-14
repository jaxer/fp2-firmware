#ifndef FP2_RADAR_TRACKS_H
#define FP2_RADAR_TRACKS_H

#include "radar_estimation.h"
#include "person_detection.h"

typedef struct {
    float state[FP2_RADAR_TRACK_DIMENSIONS];
    float last_room_state[FP2_RADAR_TRACK_DIMENSIONS];
    float origin_x;
    float origin_y;
    float visibility_origin_x;
    float visibility_origin_y;
    uint32_t age;
    uint32_t movement_passes;
    uint32_t missed_passes;
    uint32_t unmasked_inactive_passes;
    uint32_t masked_outside_zone_passes;
    uint16_t dynamic_support;
    uint16_t static_support;
    uint16_t missed_run;
    uint16_t longest_miss;
    uint16_t observed_passes;
    uint8_t slot;
    uint8_t status;
    uint8_t reference_class;
    uint8_t zone;
    uint8_t occluded_passes;
    uint8_t confirmation_hold;
    uint8_t peak_dynamic_support;
    uint8_t peak_static_support;
    bool counted;
    bool confirmed;
    bool seeded;
} Fp2RadarTrackLifecycle;

typedef struct {
    uint16_t single_track_timeout;
    uint16_t general_timeout;
    uint16_t occluded_timeout;
    uint16_t timeout_region_timeout;
    uint16_t minimum_missed_permille;
    uint16_t confirmation_age;
    uint32_t placement;
    uint32_t masked_outside_zone_timeout;
    // Separate masks for room, timeout and fallback checks.
    const uint8_t *room_mask;
    const uint8_t *timeout_mask;
    const uint8_t *fallback_mask;
    const Fp2RadarZone *zones;
    size_t zone_count;
} Fp2RadarTrackLifecycleConfig;

typedef struct {
    uint16_t counted_tracks;
    uint16_t counted_reference_tracks;
    uint8_t startup_hold;
} Fp2RadarTrackLifecycleState;

typedef struct {
    uint8_t passes[FP2_RADAR_TRACK_HISTORY_BYTES];
    uint16_t windows[FP2_RADAR_TRACK_HISTORY_WINDOWS];
} Fp2RadarTrackSupportHistory;

typedef enum {
    FP2_RADAR_KEEP_TRACK = 0,
    FP2_RADAR_RETIRE_TIMEOUT = 1,
    FP2_RADAR_RETIRE_UNCONFIRMED = 2,
    FP2_RADAR_RETIRE_TIMEOUT_REGION = 3,
    FP2_RADAR_RETIRE_REASSOCIATED = 4,
    FP2_RADAR_RETIRE_INACTIVE = 5,
    FP2_RADAR_RETIRE_MASKED_OUTSIDE_ZONE = 6,
    FP2_RADAR_RETIRE_STATIONARY = 7,
} Fp2RadarTrackRetirement;

// Test line-of-sight against counted, confirmed tracks with a smaller Y.
// The dynamic requirement selects the confirmation test.
bool fp2_radar_track_occluded(const Fp2RadarTrackLifecycle *tracks, size_t count,
                               uint8_t slot, float x, float y, float width, bool require_dynamic);

// Update the track's confirmation state. The startup flag is shared by the
// active list. A true startup_cleared output requests the startup-table
// update using this track's current location.
bool fp2_radar_confirm_track(Fp2RadarTrackLifecycle *tracks, size_t count, size_t index,
                             const Fp2RadarTrackLifecycleConfig *config,
                             uint8_t *startup_hold, bool *startup_cleared);

// Update support and loss counters and evaluate the initial missed-pass
// retirement rule. Later lifecycle rules may override this decision.
bool fp2_radar_track_miss_timeout(Fp2RadarTrackLifecycle *tracks, size_t count, size_t index,
                                  const Fp2RadarTrackLifecycleConfig *config);

// Record one pass in the 2,000-bit history and measure missed support
// in the five configured windows. Each result is rounded per thousand.
void fp2_radar_push_track_history(uint8_t history[FP2_RADAR_TRACK_HISTORY_BYTES], bool supported);
void fp2_radar_track_missed_rates(const uint8_t history[FP2_RADAR_TRACK_HISTORY_BYTES], uint32_t age,
                                  const uint16_t windows[FP2_RADAR_TRACK_HISTORY_WINDOWS],
                                  uint16_t rates[FP2_RADAR_TRACK_HISTORY_WINDOWS]);

// Apply the reference-region timeout and the first history-based retention
// rule to the decision after the miss and confirmation checks.
Fp2RadarTrackRetirement fp2_radar_track_reference_timeout(
    const Fp2RadarTrackLifecycle *tracks, size_t count, size_t index,
    const Fp2RadarTrackLifecycleConfig *config,
    const uint16_t rates[FP2_RADAR_TRACK_HISTORY_WINDOWS], Fp2RadarTrackRetirement decision);

// Run the initial per-track lifecycle gates in active-list order. The history
// already includes this frame's support from the observation pass.
Fp2RadarTrackRetirement fp2_radar_step_early_lifecycle(
    Fp2RadarTrackLifecycle *tracks, size_t count, size_t index,
    const Fp2RadarTrackLifecycleConfig *config, Fp2RadarTrackLifecycleState *state,
    const Fp2RadarTrackSupportHistory *history, bool *startup_cleared);

// Update the fallback-mask timeout counters after the per-track zone lookup.
Fp2RadarTrackRetirement fp2_radar_track_fallback_timeout(
    Fp2RadarTrackLifecycle *track, const Fp2RadarTrackLifecycleConfig *config,
    Fp2RadarTrackRetirement decision);

// Check the ten most recent accepted XY positions against their mean. The
// caller supplies the samples in oldest-first order.
bool fp2_radar_track_stationary(const float (*positions)[2], uint32_t observations, float radius);

typedef struct {
    float cluster_radius;
    float timeout_region_margin;
    uint16_t minimum_dynamic;
    uint16_t minimum_static;
    uint16_t occupied_room_dynamic;
    uint16_t occupied_room_static;
    bool bypass_motion_guard;
    bool motion_guard;
} Fp2RadarTrackBirthConfig;

typedef struct {
    float state[FP2_RADAR_TRACK_DIMENSIONS];
    float snr;
    uint16_t dynamic_count;
    uint16_t static_count;
    uint16_t point_indices[FP2_RADAR_FRAME_POINTS];
    bool counted;
} Fp2RadarTrackSeed;

// Select the candidate for the one possible allocation on this frame. The
// cooldown counts only passes with a free slot and an open motion gate.
bool fp2_radar_select_track_seed(
    const Fp2RadarPreparedPoint *points, const Fp2RadarPointAssociation *assignments,
    const Fp2RadarPointPass *pass, const Fp2RadarTrackLifecycle *tracks, size_t count,
    const Fp2RadarTrackLifecycleConfig *room, const Fp2RadarTrackBirthConfig *config,
    bool free_slot, uint8_t startup_hold, uint8_t *cooldown, Fp2RadarTrackSeed *result);

typedef struct {
    float state[FP2_RADAR_TRACK_DIMENSIONS];
    Fp2RadarMatrix covariance;
    Fp2RadarMatrix gain;
} Fp2RadarCorrection;

// Correct a predicted track from the selected position and velocity centroid.
// The state and gain on entry are the previous correction. Fewer than two
// supporting points or more than five missed passes keep both and carry the
// predicted covariance forward. The return value indicates a correction.
bool fp2_radar_correct(const Fp2RadarMotionModel *model, const Fp2RadarPrediction *predicted,
                       const Fp2RadarMatrix *innovation_inverse,
                       const float measurement[FP2_RADAR_TRACK_DIMENSIONS],
                       unsigned supporting_points, uint32_t missed_passes, Fp2RadarCorrection *track);


typedef struct {
    float origin[2];
    bool nearby_slots[FP2_RADAR_TRACK_SLOTS];
    uint8_t mode;
    uint8_t settled_passes;
    uint8_t overlap_slot;
    uint8_t overlap_passes;
    uint8_t displaced_passes;
} Fp2RadarTrackRecovery;

typedef struct {
    Fp2RadarCorrection filter;
    Fp2RadarMatrix innovation_covariance;
    Fp2RadarTrackSupportHistory history;
    float measurement[FP2_RADAR_TRACK_DIMENSIONS];
    float alternate_state[FP2_RADAR_TRACK_DIMENSIONS];
    float saved_state[FP2_RADAR_TRACK_DIMENSIONS];
    float previous_state[FP2_RADAR_TRACK_DIMENSIONS];
    float report_cache[FP2_RADAR_TRACK_DIMENSIONS];
    float positions[10][FP2_RADAR_TRACK_DIMENSIONS];
    Fp2RadarTrackRecovery recovery;
    float snr;
    float support_snr;
    float range;
    float speed;
    float bearing;
    uint32_t position_count;
    uint32_t stationary_passes;
    uint32_t rejected_centroids;
    uint32_t zone_changes;
    uint32_t cell_changes;
    uint32_t cell_passes;
    uint32_t previous_missed_passes;
    uint32_t population_zones;
    uint32_t stationary_retirement_passes;
    uint64_t missed_dynamic_history;
    uint16_t reference_window;
    uint16_t stationary_strength;
    uint8_t id;
    uint8_t pose;
    uint8_t tag;
    uint8_t persistence;
    uint8_t grid_cell;
    uint8_t point_support;
    uint8_t previous_point_support;
    uint8_t population_zone;
    uint8_t retirement_reason;
    uint8_t stationary_dynamic;
    uint8_t stationary_static;
    uint8_t saved_tag_passes;
    int8_t retained_track;
    bool alternate_room_position;
} Fp2RadarTrackEstimate;

typedef struct {
    float x;
    float y;
    uint32_t remaining;
    bool active;
} Fp2RadarRetainedTrack;

typedef struct {
    float x;
    float y;
    uint32_t remaining;
    uint8_t pose;
    bool active;
} Fp2RadarRetainedPose;

typedef struct {
    Fp2RadarPersonCenter center;
    uint16_t matching_passes;
    int8_t matched_slot;
} Fp2RadarStationaryReference;

typedef struct {
    Fp2RadarTrackLifecycle active[FP2_RADAR_TRACK_SLOTS];
    Fp2RadarTrackEstimate estimates[FP2_RADAR_TRACK_SLOTS];
    Fp2RadarTrackLifecycleState lifecycle;
    uint8_t free_slots[FP2_RADAR_TRACK_SLOTS];
    uint8_t zone_population[FP2_RADAR_MAX_ZONES + 1];
    uint8_t reported_zone_counts[32];
    uint8_t previous_reported_zone_counts[32];
    uint8_t timeout_departures[32];
    Fp2RadarRetainedTrack retained_tracks[FP2_RADAR_TRACK_SLOTS];
    Fp2RadarRetainedPose retained_poses[FP2_RADAR_TRACK_SLOTS];
    bool near_range_tracks[FP2_RADAR_TRACK_SLOTS];
    uint8_t active_count;
    uint8_t free_count;
    uint8_t next_id;
    uint8_t birth_cooldown;
    uint8_t retained_count;
    bool reference_mask_seen;
    bool previous_reference_mask;
    Fp2RadarPersonTrack *person_tracks;
    bool classify_person;
    Fp2RadarStationaryReference stationary_references[FP2_RADAR_TRACK_SLOTS];
} Fp2RadarTrackPool;


void fp2_radar_init_track_pool(Fp2RadarTrackPool *pool);
void fp2_radar_reset_track_queue(Fp2RadarTrackPool *pool);

typedef struct {
    float radius;
    float fallback_radius;
    float reserve_radius;
    float timeout_region_margin;
    // Bit N enables the same-zone shortcut for zone N.
    uint32_t same_zone_gate;
} Fp2RadarFrameAssociationConfig;

typedef struct {
    Fp2RadarPrediction track[FP2_RADAR_TRACK_SLOTS];
    Fp2RadarMatrix inverse[FP2_RADAR_TRACK_SLOTS];
    Fp2RadarPointAssociation points[FP2_RADAR_FRAME_POINTS];
    Fp2RadarPointGroups groups;
    uint8_t accepted[FP2_RADAR_TRACK_SLOTS];
    uint8_t startup_cleared_slot;
} Fp2RadarFrameAssociation;

// Apply a reference-mask transition, predict every occupied slot, then assign
// the prepared dynamic and static points. A startup_cleared_slot other than
// UINT8_MAX requests the startup-table update for that slot.
// The three assignment passes traverse the pool in active-list order. The
// workspace holds the covariance and point assignments for the correction pass.
bool fp2_radar_associate_tracks(Fp2RadarTrackPool *pool, const Fp2RadarMotionModel *model,
                                const Fp2RadarPreparedPoint *points, const Fp2RadarPointPass *pass,
                                const Fp2RadarTrackLifecycleConfig *room,
                                const Fp2RadarFrameAssociationConfig *config,
                                Fp2RadarFrameAssociation *result);

typedef struct {
    float prediction_weight;
    float speed_threshold;
    bool bypass_centroid_gates;
    bool motion_guard;
} Fp2RadarFrameUpdateConfig;

typedef struct {
    uint8_t startup_cleared_slot;
    bool no_motion_measurement;
    bool no_point_support;
} Fp2RadarFrameUpdate;

// Consume the ordered point assignments and update every occupied slot.
// The startup slot, if set, requests a table update at its last room position.
bool fp2_radar_update_tracks(Fp2RadarTrackPool *pool, const Fp2RadarMotionModel *model,
                              const Fp2RadarPreparedPoint *points, const Fp2RadarPointPass *pass,
                              const Fp2RadarFrameAssociation *association, const Fp2RadarTrackLifecycleConfig *room,
                              const Fp2RadarFrameUpdateConfig *config, Fp2RadarFrameUpdate *result);

// Consume the oldest free slot, initialize the motion and history state and
// append to the active list. The four windows are the room's birth defaults.
// The seed's indices come from this frame and leave in increasing XY distance
// from its centroid, in input order for ties.
bool fp2_radar_allocate_track(Fp2RadarTrackPool *pool, Fp2RadarTrackSeed *seed,
                               const Fp2RadarPreparedPoint *points,
                               const Fp2RadarMatrix *initial_covariance,
                               const Fp2RadarTrackLifecycleConfig *room, float timeout_region_margin,
                               const uint16_t windows[FP2_RADAR_TRACK_HISTORY_WINDOWS - 1],
                               uint8_t *slot);

// Try the one allocation allowed on this frame and return its seed and slot.
bool fp2_radar_birth_track(Fp2RadarTrackPool *pool, const Fp2RadarPreparedPoint *points,
                            const Fp2RadarPointAssociation *assignments, const Fp2RadarPointPass *pass,
                            const Fp2RadarTrackLifecycleConfig *room, const Fp2RadarTrackBirthConfig *config,
                            const Fp2RadarMatrix *initial_covariance,
                            const uint16_t windows[FP2_RADAR_TRACK_HISTORY_WINDOWS - 1],
                            Fp2RadarTrackSeed *seed, uint8_t *slot);

// Recycle a retired slot at the tail of the free queue. Apply retirement
// effects involving other tracks before removing this slot from the list.
bool fp2_radar_remove_track(Fp2RadarTrackPool *pool, size_t index,
                             const Fp2RadarTrackLifecycleConfig *room);

typedef struct {
    float timeout_region_margin;
    uint32_t near_range;
    bool directional_motion;
} Fp2RadarTrackDepartureConfig;

typedef struct {
    uint8_t motion[2];
    uint8_t motion_count;
    bool empty_report;
} Fp2RadarTrackDeparture;

// Tick the retained-location table once after allocation.
void fp2_radar_age_retained_tracks(Fp2RadarTrackPool *pool);

// Apply a decided retirement or a forced removal. A false return keeps the
// track. A true return recycles its slot or empties the active list.
bool fp2_radar_retire_track(Fp2RadarTrackPool *pool, size_t index, const Fp2RadarTrackLifecycleConfig *room,
                            const Fp2RadarTrackDepartureConfig *config, Fp2RadarPointHistory *history,
                            Fp2RadarTrackRetirement decision, bool forced, Fp2RadarTrackDeparture *departure);

// Keep a learned background reference near a confirmed stationary track.
void fp2_radar_refresh_track_reference(Fp2RadarTrackPool *pool, size_t index,
                                       const Fp2RadarTrackLifecycleConfig *room, float margin, bool nearby);

typedef struct {
    uint8_t type;
    uint8_t detail;
} Fp2RadarTrackZoneRetention;

typedef struct {
    Fp2RadarTrackZoneRetention zones[FP2_RADAR_MAX_ZONES + 1];
    uint16_t base_missed_permille;
    uint16_t long_missed_permille;
    uint16_t longest_missed_permille;
    uint16_t maximum_windows[3];
    bool fast_window_growth_with_room_mask;
    uint32_t stationary_timeout;
} Fp2RadarTrackRetentionConfig;

// Apply zone and fallback-mask retention after the initial timeout checks.
// Update movement counters and the adaptive support window for the next pass.
Fp2RadarTrackRetirement fp2_radar_step_track_retention(
    Fp2RadarTrackLifecycle *track, Fp2RadarTrackEstimate *estimate,
    const Fp2RadarTrackLifecycleConfig *room, const Fp2RadarTrackRetentionConfig *config,
    const uint16_t rates[FP2_RADAR_TRACK_HISTORY_WINDOWS], Fp2RadarTrackRetirement decision);

// Refresh the population used by the lifecycle pass before visiting its slots.
void fp2_radar_refresh_track_zones(Fp2RadarTrackPool *pool, const Fp2RadarTrackLifecycleConfig *room,
                                   uint16_t initial_window);

// Check for a duplicate birth and apply the fallback-mask timers before the
// stationary retirement rule. The active-list index selects the newborn.
Fp2RadarTrackRetirement fp2_radar_step_late_lifecycle(
    Fp2RadarTrackPool *pool, size_t index, const Fp2RadarTrackLifecycleConfig *room,
    Fp2RadarTrackRetirement decision);

// Check the stationary retirement timer and update the point background when
// the track expires in an unobstructed cell. Points are dynamic-first.
Fp2RadarTrackRetirement fp2_radar_step_stationary_lifecycle(
    Fp2RadarTrackPool *pool, size_t index, const Fp2RadarTrackLifecycleConfig *room,
    const Fp2RadarTrackRetentionConfig *config, const Fp2RadarPreparedPoint *points,
    const Fp2RadarPointPass *pass, Fp2RadarPointHistory *history, Fp2RadarTrackRetirement decision);

// Save the state used by the next frame before carrying out any retirement.
void fp2_radar_commit_track_pass(Fp2RadarTrackPool *pool, size_t index, bool motion_guard,
                                  Fp2RadarTrackRetirement decision);

typedef enum {
    FP2_RADAR_TRACK_EVENT_MOTION,
    FP2_RADAR_TRACK_EVENT_EMPTY_REPORT,
    FP2_RADAR_TRACK_EVENT_BACKGROUND_READY,
} Fp2RadarTrackEvent;

typedef void (*Fp2RadarEmitTrackEvent)(void *context, Fp2RadarTrackEvent event, uint8_t value);

typedef struct {
    Fp2RadarTrackRetentionConfig retention;
    Fp2RadarTrackDepartureConfig departure;
    uint16_t initial_window;
    bool motion_guard;
} Fp2RadarTrackFinishConfig;

// Report departures and retire the active tracks before a scene reboot.
void fp2_radar_flush_tracks(Fp2RadarTrackPool *pool, const Fp2RadarTrackLifecycleConfig *room,
                            const Fp2RadarTrackDepartureConfig *config,
                            Fp2RadarEmitTrackEvent emit, void *context);

void fp2_radar_retire_false_tracks(Fp2RadarTrackPool *pool, const Fp2RadarTrackLifecycleConfig *room,
                                   const Fp2RadarTrackDepartureConfig *config, Fp2RadarPointHistory *history,
                                   Fp2RadarEmitTrackEvent emit, void *context);

// Run the normal post-allocation pass in active order. The optional event
// sink receives motion and explicit empty-target reports in emission order.
void fp2_radar_finish_tracks(Fp2RadarTrackPool *pool, const Fp2RadarPreparedPoint *points,
                              const Fp2RadarPointPass *pass, Fp2RadarPointHistory *history,
                              const Fp2RadarTrackLifecycleConfig *room, const Fp2RadarTrackFinishConfig *config,
                              Fp2RadarEmitTrackEvent emit, void *context);

typedef struct {
    Fp2RadarTrack tracks[FP2_RADAR_TRACK_SLOTS];
    uint32_t ages[FP2_RADAR_TRACK_SLOTS];
    uint8_t rotating_ids[FP2_RADAR_TRACK_SLOTS];
    uint8_t position_status[FP2_RADAR_TRACK_SLOTS];
    uint8_t zone_counts[32];
    uint16_t outside_room_slots;
    uint16_t count;
} Fp2RadarTrackReport;

bool fp2_radar_record_edge_track(uint8_t visited[FP2_RADAR_MASK_BYTES], uint32_t placement,
                                 const Fp2RadarTrack *track);
void fp2_radar_edge_candidate(const uint8_t visited[FP2_RADAR_MASK_BYTES],
                              uint8_t mask[FP2_RADAR_MASK_BYTES]);

// Project a normal-mode tracker frame in active-list order. A set slot bit in
// outside_room_slots requests forced retirement through the lifecycle handler.
void fp2_radar_project_tracks(Fp2RadarTrackPool *pool, const Fp2RadarTrackLifecycleConfig *room,
                              bool bypass_position_hold, Fp2RadarTrackReport *report);

// Average the elevation angles of points with a track owner and convert to
// degrees. With no owned points, reuse the previous average while a track is reported.
float fp2_radar_frame_elevation(const Fp2RadarPreparedPoint *points,
                                 const Fp2RadarPointAssociation *assignments,
                                 size_t point_count, size_t reported_count, float *previous);


#endif
