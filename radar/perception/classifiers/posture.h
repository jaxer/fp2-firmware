#ifndef FP2_RADAR_POSTURE_H
#define FP2_RADAR_POSTURE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { FP2_RADAR_POSTURE_FRAMES = 25, FP2_RADAR_POSTURE_VOTES = 56, FP2_RADAR_POSTURE_POINTS = 30 };

typedef struct {
    float x;
    float y;
    float height;
    float velocity[3];
} Fp2RadarPosturePoint;

typedef struct {
    float height;
    float x;
    float y;
    float velocity[3];
} Fp2RadarPostureObservation;

typedef struct Fp2RadarPosture {
    Fp2RadarPostureObservation observations[FP2_RADAR_POSTURE_FRAMES];
    uint8_t usable[FP2_RADAR_POSTURE_FRAMES];
    uint8_t events[FP2_RADAR_POSTURE_FRAMES];
    uint32_t votes[FP2_RADAR_POSTURE_VOTES];
    int frames;
    unsigned vote_count;
    uint16_t unsupported_frames;
    uint16_t class_frames;
    uint8_t pose;
    uint8_t class;
    uint8_t immobile_warmup;
    uint8_t recent_support;
    uint8_t event_threshold;
    bool immobile;
    bool ready;
    float displacement;
    float previous_displacement;
    float class_x;
    float class_y;
    float recovery_displacements[5];
    size_t recovery_count;
} Fp2RadarPosture;

void fp2_radar_posture_reset(Fp2RadarPosture *state, uint8_t inherited_pose);
uint8_t fp2_radar_posture_step(Fp2RadarPosture *state, const Fp2RadarPosturePoint *points, size_t count,
                               bool has_support, uint8_t moving_points);

#endif
