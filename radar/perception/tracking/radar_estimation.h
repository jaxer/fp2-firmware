#ifndef FP2_RADAR_ESTIMATION_H
#define FP2_RADAR_ESTIMATION_H

#include "radar_points.h"

typedef struct {
    float values[FP2_RADAR_TRACK_DIMENSIONS * FP2_RADAR_TRACK_DIMENSIONS];
} Fp2RadarMatrix;

typedef struct {
    Fp2RadarMatrix transition;
    Fp2RadarMatrix observation;
    Fp2RadarMatrix process_noise;
    Fp2RadarMatrix measurement_noise;
} Fp2RadarMotionModel;

// Set up the constant-velocity model for the configured frame interval.
void fp2_radar_motion_model(float frame_seconds, Fp2RadarMotionModel *model,
                            Fp2RadarMatrix *initial_covariance);

typedef struct {
    float state[FP2_RADAR_TRACK_DIMENSIONS];
    Fp2RadarMatrix covariance;
    Fp2RadarMatrix innovation_covariance;
} Fp2RadarPrediction;

// Performs the prediction and innovation-covariance stages of the ARM tracker.
// State is ordered x, y, vx, vy. Matrices use row-major order.
void fp2_radar_predict(const Fp2RadarMotionModel *model,
                       const float state[FP2_RADAR_TRACK_DIMENSIONS],
                       const Fp2RadarMatrix *covariance, Fp2RadarPrediction *result);

// Compute the adjugate and return the determinant. A zero determinant
// leaves the IEEE floating-point division results in inverse.
float fp2_radar_invert_innovation(const Fp2RadarMatrix *innovation, Fp2RadarMatrix *inverse);

// Evaluate the association score for a point in the track's Cartesian frame.
float fp2_radar_association_score(const Fp2RadarPrediction *predicted,
                                  const Fp2RadarMatrix *innovation_inverse,
                                  const Fp2RadarCartesianPoint *point);

typedef struct {
    float predicted_range;
    float radius;
    float reserve_radius;
    int nearest_group;
    int gate_zone;
    uint8_t id;
    uint8_t tag;
    bool tags_points;
    bool can_replace;
    bool near_other_track;
    bool can_replace_near_other_track;
    bool keep_closer_owner;
} Fp2RadarAssociationTrack;

typedef struct {
    float score;
    float distance_squared;
    uint8_t owner;
    uint8_t tag;
    bool replaced;
} Fp2RadarPointAssociation;

// Evaluate one candidate in the first association pass. Seed owner from the
// prepared point classification and use -1 for an absent group or gate zone.
// The caller supplies the result of the active exclusion check for proximity
// to another track. A true return counts toward this track's accepted points.
bool fp2_radar_associate_candidate(const Fp2RadarPrediction *predicted,
                                   const Fp2RadarMatrix *innovation_inverse,
                                   const Fp2RadarAssociationTrack *track,
                                   const Fp2RadarPreparedPoint *point, uint8_t group,
                                   bool is_static, bool excluded_by_other_track,
                                   Fp2RadarPointAssociation *assignment);

// Retry a track that accepted no points in the first pass, using its alternate
// state and radius. This pass only claims points without a track owner.
bool fp2_radar_associate_fallback(const Fp2RadarPrediction *alternate,
                                  const Fp2RadarMatrix *innovation_inverse,
                                  const Fp2RadarAssociationTrack *track,
                                  const Fp2RadarPreparedPoint *point, uint8_t group,
                                  uint32_t placement, const uint8_t *room_mask,
                                  Fp2RadarPointAssociation *assignment);

// For tracks tagged for saved-state comparison, select the saved state if its
// point strength or point count is at least as high as the current state's.
bool fp2_radar_prefer_saved_state(const Fp2RadarPrediction *prediction,
                                  const float saved_state[FP2_RADAR_TRACK_DIMENSIONS],
                                  const Fp2RadarMatrix *innovation_inverse,
                                  const Fp2RadarAssociationTrack *track,
                                  const Fp2RadarPreparedPoint *points,
                                  const Fp2RadarPointAssociation *assignments, size_t count);

// Revisit a point after the saved state replaces the prediction. The caller
// supplies the track's replacement permission for this pass.
bool fp2_radar_reassign_saved_candidate(const Fp2RadarPrediction *restored,
                                         const Fp2RadarMatrix *innovation_inverse,
                                         const Fp2RadarAssociationTrack *track,
                                         const Fp2RadarPreparedPoint *point, uint8_t group,
                                         bool is_static, bool may_replace_owned,
                                         Fp2RadarPointAssociation *assignment);

typedef struct {
    float score_sum[FP2_RADAR_TRACK_DIMENSIONS];
    float snr_sum[FP2_RADAR_TRACK_DIMENSIONS];
    float weight;
    float snr;
    float height_sum;
    uint16_t dynamic_count;
    uint16_t static_count;
    uint16_t replaced_count;
    uint16_t indices[FP2_RADAR_FRAME_POINTS];
} Fp2RadarTrackObservations;

// Collect the centroid inputs in frame order. The point arrays hold
// dynamic points first.
bool fp2_radar_collect_observations(uint8_t track_id,
                                    const Fp2RadarPreparedPoint *points,
                                    const Fp2RadarPointAssociation *assignments,
                                    size_t dynamic_count, size_t static_count,
                                    Fp2RadarTrackObservations *observations);

// Form the preliminary measurement before the track-status gates.
// The return value reports whether a weighted centroid was used. A zero SNR
// weight copies the prediction. A zero score weight keeps the prior measurement.
bool fp2_radar_form_centroid(const Fp2RadarPrediction *prediction,
                             const Fp2RadarTrackObservations *observations,
                             float prediction_weight,
                             float measurement[FP2_RADAR_TRACK_DIMENSIONS]);


#endif
