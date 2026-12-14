#ifndef FP2_RADAR_PERSON_DETECTION_H
#define FP2_RADAR_PERSON_DETECTION_H

#include "posture.h"

enum {
    FP2_RADAR_PERSON_WINDOW = 10,
    FP2_RADAR_PERSON_BINS = 20,
    FP2_RADAR_PERSON_FEATURES = 144,
    FP2_RADAR_PERSON_PAIRS = FP2_RADAR_PERSON_FEATURES * (FP2_RADAR_PERSON_FEATURES - 1) / 2,
    FP2_RADAR_PERSON_CENTER_WINDOW = 5,
    FP2_RADAR_PERSON_PEERS = 9,
    FP2_RADAR_PERSON_TRAJECTORY = 60,
    FP2_RADAR_PERSON_PENDING = -1,
};

enum {
    FP2_RADAR_PERSON_UNKNOWN = -1,
    FP2_RADAR_PERSON_OTHER = 0,
    FP2_RADAR_PERSON_MOVING = 1,
    FP2_RADAR_PERSON_STATIONARY = 2,
};

typedef struct {
    float minimum[4];
    float maximum[4];
    float mean_height;
    uint8_t x_bins[FP2_RADAR_PERSON_BINS];
    uint8_t height_bins[FP2_RADAR_PERSON_BINS];
    uint8_t count;
} Fp2RadarPersonObservation;

typedef struct {
    Fp2RadarPersonObservation history[FP2_RADAR_PERSON_WINDOW];
    float height_widths[FP2_RADAR_PERSON_WINDOW];
    uint8_t observations;
    int8_t height_samples;
    int8_t decision;
} Fp2RadarPersonDetection;

typedef struct {
    float offset;
    float scale;
    float bias;
    float mean[FP2_RADAR_PERSON_FEATURES];
    float deviation[FP2_RADAR_PERSON_FEATURES];
    float linear[FP2_RADAR_PERSON_FEATURES];
    float diagonal[FP2_RADAR_PERSON_FEATURES];
    float pairs[FP2_RADAR_PERSON_PAIRS];
} Fp2RadarPersonModel;

typedef struct {
    float x;
    float y;
} Fp2RadarPersonCenter;

typedef struct {
    uint8_t slot;
    int8_t subtype;
} Fp2RadarPersonNeighbor;

typedef struct {
    Fp2RadarPersonDetection detection;
    Fp2RadarPersonCenter recent_centers[FP2_RADAR_PERSON_CENTER_WINDOW];
    uint16_t moving_frames;
    uint16_t missed_support;
    uint16_t repeated_votes;
    uint8_t center_count;
    uint8_t votes;
    uint8_t positive_votes;
    uint8_t vote_zone;
    int8_t subtype;
    int8_t previous_subtype;
    bool initialized;
    bool armed;
    bool moving;
    bool rechecking;
    bool waiting_for_zone;
    bool reused_nonperson;
    bool isolated;
    bool pending_separation;
    bool splitting;
    bool traveled_after_split;
    bool reference_armed;
    int8_t reported_subtype;
    int8_t group_subtype;
    uint8_t neighbor_count;
    uint8_t separated_count;
    uint8_t trajectory_count;
    Fp2RadarPersonNeighbor neighbors[FP2_RADAR_PERSON_PEERS];
    Fp2RadarPersonNeighbor separated[FP2_RADAR_PERSON_PEERS];
    Fp2RadarPersonCenter split_center;
    Fp2RadarPersonCenter trajectory[FP2_RADAR_PERSON_TRAJECTORY];
    bool reference_saved;
    Fp2RadarPersonCenter reference_center;
} Fp2RadarPersonTrack;

typedef struct {
    Fp2RadarPersonCenter center;
    Fp2RadarPersonCenter origin;
    uint8_t zone;
    uint8_t previous_pose;
    bool enabled;
    bool confirmed;
    bool counted;
    bool zone_has_one_track;
} Fp2RadarPersonFrame;

typedef struct {
    Fp2RadarPersonTrack *track;
    Fp2RadarPersonFrame *frame;
    uint8_t slot;
} Fp2RadarPersonSlot;

void fp2_radar_person_reset(Fp2RadarPersonDetection *state);

// The first feature vector is available after ten nonempty observations.
// Moving velocities use the unmodified radial value.
bool fp2_radar_person_observe(Fp2RadarPersonDetection *state, const Fp2RadarPosturePoint *points,
                             const float *radial_velocity, size_t count,
                             float features[FP2_RADAR_PERSON_FEATURES]);

// The caller supplies coefficients from the matching radar release. Scores
// below zero select class one.
float fp2_radar_person_score(const Fp2RadarPersonModel *model, const float features[FP2_RADAR_PERSON_FEATURES]);

// The track classifier asks for one vote and caches it until a new trial.
int fp2_radar_person_classify(Fp2RadarPersonDetection *state, const Fp2RadarPersonModel *model,
                             const Fp2RadarPosturePoint *points, const float *radial_velocity, size_t count);

// Apply while the track's person subtype is one. Preserve the native swap
// order in the retained prefix for the next feature and posture reductions.
size_t fp2_radar_person_filter_height(const Fp2RadarPersonDetection *state, Fp2RadarPosturePoint *points,
                                     float *radial_velocity, size_t count);

void fp2_radar_person_track_reset(Fp2RadarPersonTrack *track, bool enabled, bool reused_nonperson);

// The active slots follow tracker order. Updating index can rearm votes on
// its neighbors. The frame receives the updated center and the return value
// gives the extent of the reordered cloud for posture.
size_t fp2_radar_person_track_update(const Fp2RadarPersonSlot *active, size_t active_count, size_t index,
                                     const Fp2RadarPersonModel *model, Fp2RadarPosturePoint *points,
                                     float *radial_velocity, size_t count);

// Remove a member's group links before removing or reusing its slot.
void fp2_radar_person_track_retire(const Fp2RadarPersonSlot *active, size_t active_count, size_t index);

#endif
