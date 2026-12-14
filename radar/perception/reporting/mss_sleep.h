#ifndef FP2_RADAR_MSS_SLEEP_H
#define FP2_RADAR_MSS_SLEEP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "radar_sleep_vitals.h"
#include "normal_attributes.h"

enum {
    FP2_MSS_SLEEP_DSP_VITALS_SIZE = FP2_RADAR_SLEEP_VITALS_SIZE,
    FP2_MSS_SLEEP_DSP_WAVEFORM_LENGTH = FP2_RADAR_SLEEP_TRACE_SAMPLES,
    FP2_MSS_SLEEP_VITALS_ATTRIBUTE = FP2_ATTR_SLEEP_VITALS,
    FP2_MSS_SLEEP_BREATH_HISTORY = 30,
    FP2_MSS_SLEEP_VITALS_PAYLOAD_SIZE = 17,
};

typedef Fp2RadarSleepDspVitals Fp2MssSleepDspVitals;

// Copy the DSP-owned result into ARM-owned memory before releasing the frame.
bool fp2_mss_sleep_decode_dsp_vitals(Fp2MssSleepDspVitals *vitals, const void *buffer, size_t size);

// Zero-initialize when starting the sleep scene.
typedef struct {
    float samples[FP2_MSS_SLEEP_BREATH_HISTORY];
    float value;
    uint8_t next;
} Fp2MssSleepBreathHistory;

typedef struct {
    uint8_t target_id;
    uint8_t reserved_after_id[2];
    uint8_t heart_rate;
    uint8_t reserved_after_heart_rate;
    uint8_t heart_confidence;
    uint8_t breath_rate;
    uint8_t reserved_after_breath_rate;
    uint8_t breath_confidence;
    uint8_t count;
    uint8_t motion;
    uint8_t stage;
} Fp2MssSleepVitals;

// The frame number is the counter from the DSP frame header. The three
// sleep-state bytes are the ARM sleep classifier's current outputs.
Fp2MssSleepVitals fp2_mss_sleep_vitals(Fp2MssSleepBreathHistory *history, uint32_t frame_number,
                                     uint8_t target_id, float heart_rate, float breath_rate,
                                     uint8_t count, uint8_t motion, uint8_t stage);

// Write the attribute, octet tag, octet count, and 12-byte record. The
// caller passes this payload to the common host REPORT frame encoder.
void fp2_mss_sleep_vitals_payload(uint8_t payload[FP2_MSS_SLEEP_VITALS_PAYLOAD_SIZE],
                                  const Fp2MssSleepVitals *vitals);

typedef struct {
    uint64_t frames;
    uint32_t version_frames;
    uint32_t target_frames;
    uint32_t vital_frames;
    uint32_t sleep_state;
    uint32_t presence;
    Fp2MssSleepVitals previous_vitals;
    uint8_t event;
    uint8_t previous_stage;
    uint8_t previous_breath_rate;
    uint8_t previous_in_bed;
    uint8_t holdover_frames;
    bool entered_bed;
} Fp2MssSleepReportState;

typedef struct {
    uint32_t installation_orientation;
    uint32_t room_placement;
    uint32_t sleep_zone_mount;
    uint16_t bed_width_centimeters;
    uint16_t software_version;
    bool target_reports;
    bool configuring_bed;
} Fp2MssSleepReportSettings;

typedef struct {
    Fp2MssSleepVitals vitals;
    float target_x;
    float target_y;
    uint8_t target_id;
    uint8_t in_bed;
    bool target_present;
} Fp2MssSleepReportFrame;

// The payload is valid for the duration of the callback. Operation is the
// common host wire QUERY (1) or REPORT (5) command.
typedef void (*Fp2MssSleepReportEmit)(void *context, uint8_t operation,
                                      const uint8_t *payload, size_t size);

// Explicit no-acquisition heartbeat. It does not change the report state or
// claim a physiological measurement.
void fp2_mss_sleep_report_unacquired(Fp2MssSleepReportEmit emit, void *context, bool targets);

// Call once for each classifier result. Initialize the state to zero at boot.
void fp2_mss_sleep_report_frame(Fp2MssSleepReportState *state,
                                const Fp2MssSleepReportSettings *settings,
                                const Fp2MssSleepReportFrame *frame,
                                Fp2MssSleepReportEmit emit, void *context);

#endif
