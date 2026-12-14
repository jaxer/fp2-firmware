#ifndef FP2_RADAR_MSS_FALL_PRESENCE_H
#define FP2_RADAR_MSS_FALL_PRESENCE_H

#include "radar.h"

enum {
    FP2_RADAR_FALL_ENERGY_BINS = 74,
    FP2_RADAR_FALL_AMBIENT_SAMPLES = 600,
};

// Payload stored in the radar settings after explicit room calibration.
typedef struct {
    uint8_t bins[FP2_RADAR_FALL_ENERGY_BINS];
    uint8_t level;
} Fp2RadarFallPresenceBaseline;

typedef struct {
    uint16_t bins[FP2_RADAR_FALL_ENERGY_BINS];
    uint16_t level;
} Fp2RadarFallPresenceThresholds;

typedef struct {
    Fp2RadarFallPresenceThresholds threshold;
    Fp2RadarFallPresenceThresholds saved_threshold;
    Fp2RadarFallPresenceThresholds previous_threshold;
    Fp2RadarFallPresenceThresholds calibration;
    uint16_t ambient[FP2_RADAR_FALL_AMBIENT_SAMPLES];
    uint32_t evaluation_frames;
    uint32_t present_frames;
    uint32_t absent_frames;
    uint16_t ambient_count;
    uint16_t stable_windows;
    uint16_t motion_hold;
    uint16_t acquisition_hits;
    uint16_t quiet_bins;
    uint16_t longest_quiet_bins;
    uint16_t weak_frames;
    uint16_t weak_limit;
    uint16_t learning_delay;
    uint16_t explicit_samples;
    uint16_t background_samples;
    uint16_t saved_threshold_trial;
    uint8_t background_rounds;
    bool background_enabled;
    bool saved_valid;
    bool evaluation_running;
    bool presence_seen;
    bool motion;
    bool presence;
} Fp2RadarFallPresence;

void fp2_radar_fall_presence_init(Fp2RadarFallPresence *state,
                                 const Fp2RadarFallPresenceBaseline *saved);

// Update motion and presence only when the DSP processing flag is 1. A true
// return writes a new baseline, which the caller saves and uses to end the
// explicit calibration request. The decoder owns the retained tail of bins.
bool fp2_radar_fall_presence_step(Fp2RadarFallPresence *state, const Fp2RadarFallFrameMessage *frame,
                                 bool calibrating, Fp2RadarFallPresenceBaseline *baseline);

#endif
