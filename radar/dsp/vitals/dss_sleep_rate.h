#ifndef FP2_DSS_SLEEP_RATE_H
#define FP2_DSS_SLEEP_RATE_H

#include "dss_sleep_spectrum.h"
#include "dss_sleep_vital_log.h"

enum { FP2_DSS_SLEEP_BREATH_HISTORY = 5 };
enum { FP2_DSS_SLEEP_HEARTBEAT_CANDIDATES = 5 };

typedef struct {
    float recent[FP2_DSS_SLEEP_BREATH_HISTORY];
    float previous_rate;
    uint8_t activity_age;
    uint8_t activity_held;
    uint8_t qualifier;
    uint8_t samples;
} Fp2DssSleepBreathingRate;

typedef struct {
    float rate;
    float confidence;
} Fp2DssSleepRate;

// Begin with zero state. Activity and qualifier come from the runtime setting
// words, with qualifier taken from the low byte of its truncated float.
void fp2_dss_sleep_breathing_rate(const float power[FP2_DSS_SLEEP_BREATHING_BINS],
                                 float activity, uint8_t qualifier,
                                 Fp2DssSleepBreathingRate *state, Fp2DssSleepRate *result);
void fp2_dss_sleep_breathing_rate_logged(const float power[FP2_DSS_SLEEP_BREATHING_BINS],
                                        float activity, uint8_t qualifier,
                                        Fp2DssSleepBreathingRate *state, Fp2DssSleepRate *result,
                                        Fp2DssSleepVitalLog *log);

typedef struct {
    uint16_t bins[FP2_DSS_SLEEP_HEARTBEAT_CANDIDATES];
    float heights[FP2_DSS_SLEEP_HEARTBEAT_CANDIDATES];
    uint8_t count;
} Fp2DssSleepHeartbeatBand;

typedef struct {
    Fp2DssSleepHeartbeatBand lower;
    Fp2DssSleepHeartbeatBand upper;
    float band_sum;
} Fp2DssSleepHeartbeatCandidates;

// Select the mode 9 heartbeat bands before harmonic scoring. Heights are
// percentages of each band's strongest peak.
void fp2_dss_sleep_heartbeat_candidates(const float power[FP2_DSS_SLEEP_HEARTBEAT_BINS],
                                       uint8_t qualifier, Fp2DssSleepHeartbeatCandidates *result);

typedef struct {
    uint16_t bins[FP2_DSS_SLEEP_HEARTBEAT_CANDIDATES];
    uint16_t scores[FP2_DSS_SLEEP_HEARTBEAT_CANDIDATES];
    uint16_t selected_bin;
    uint16_t highest_score;
} Fp2DssSleepHeartbeatVotes;

// Compare the half- and third-frequency hypotheses of each upper peak with
// the lower peaks. Record the first strongest hypothesis.
void fp2_dss_sleep_heartbeat_votes(const Fp2DssSleepHeartbeatCandidates *candidates,
                                  uint8_t qualifier, Fp2DssSleepHeartbeatVotes *votes);

enum {
    FP2_DSS_SLEEP_HEART_BIN_HISTORY = 10,
    FP2_DSS_SLEEP_HEART_RATE_HISTORY = 60,
};

typedef struct {
    uint16_t bins[FP2_DSS_SLEEP_HEART_BIN_HISTORY];
    uint16_t previous_bin;
    float previous_rate;
    uint8_t rates[FP2_DSS_SLEEP_HEART_RATE_HISTORY];
    uint8_t mismatches;
    uint8_t bin_count;
    uint8_t rate_cursor;
    uint8_t rate_count;
} Fp2DssSleepHeartbeatRate;

// Begin with zero state. Use the activity latch and qualifier from the
// current breathing-rate update.
void fp2_dss_sleep_heartbeat_rate(const float power[FP2_DSS_SLEEP_HEARTBEAT_BINS],
                                 bool activity_held, uint8_t qualifier,
                                 Fp2DssSleepHeartbeatRate *state, Fp2DssSleepRate *result);
void fp2_dss_sleep_heartbeat_rate_logged(const float power[FP2_DSS_SLEEP_HEARTBEAT_BINS],
                                        bool activity_held, uint8_t qualifier,
                                        Fp2DssSleepHeartbeatRate *state, Fp2DssSleepRate *result,
                                        Fp2DssSleepVitalLog *log);

#endif
