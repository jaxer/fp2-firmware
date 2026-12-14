#ifndef FP2_RADAR_FRAME_H
#define FP2_RADAR_FRAME_H

#include "radar_tracks.h"

typedef struct {
    Fp2RadarTrackLifecycleConfig room;
    Fp2RadarPointOrientation orientation;
    Fp2RadarMotionModel motion;
    Fp2RadarMatrix initial_covariance;
    Fp2RadarFrameAssociationConfig association;
    Fp2RadarFrameUpdateConfig update;
    Fp2RadarTrackBirthConfig birth;
    Fp2RadarTrackFinishConfig finish;
    uint16_t birth_windows[FP2_RADAR_TRACK_HISTORY_WINDOWS - 1];
    float height_limit;
    float room_margin;
    struct Fp2RadarPosture *posture;
    bool classify_posture;
    bool classify_person;
    Fp2RadarPersonTrack *person_tracks;
    const Fp2RadarPersonModel *person_model;
} Fp2RadarFrameConfig;


typedef struct {
    Fp2RadarPointHistory background;
    Fp2RadarTrackPool tracks;
    float previous_elevation;
} Fp2RadarFrameTracker;

typedef struct {
    Fp2RadarPreparedPoint points[FP2_RADAR_FRAME_POINTS];
    Fp2RadarFrameAssociation association;
    Fp2RadarTrackSeed seed;
    Fp2RadarPointPass point_pass;
    Fp2RadarFrameUpdate update;
    Fp2RadarTrackReport report;
    float elevation_degrees;
} Fp2RadarFrameWorkspace;

// Set the normal tracker constructor's defaults for the radar frame period.
// The application supplies the room masks, zones and orientation settings.
void fp2_radar_default_frame_config(Fp2RadarFrameConfig *config, float frame_seconds);
void fp2_radar_init_frame_tracker(Fp2RadarFrameTracker *tracker);

// Run a complete normal-mode tracker frame before acknowledging the DSP
// buffer. Points remain owned by the caller. The workspace holds the report
// and point-pass state until the next call. The update flags, association
// timeout margin and birth windows apply across the tracker stages.
bool fp2_radar_process_frame(Fp2RadarFrameTracker *tracker, const Fp2RadarFrameConfig *config,
                              const Fp2RadarFrameDescriptor *frame, const Fp2RadarPoint *points,
                              const Fp2RadarBackgroundCell *saved_background, Fp2RadarFrameWorkspace *workspace,
                              Fp2RadarEmitTrackEvent emit, void *context);


#endif
