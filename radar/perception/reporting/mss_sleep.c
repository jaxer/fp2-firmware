#include "mss_sleep.h"
#include "normal_attributes.h"
#include "wire_constants.h"

#include <string.h>

_Static_assert(offsetof(Fp2MssSleepDspVitals, breath_deviation) == 4, "DSP rate field offset");
_Static_assert(offsetof(Fp2MssSleepDspVitals, waveforms) == 20, "DSP waveform offset");
_Static_assert(offsetof(Fp2MssSleepDspVitals, auxiliary) == 140, "DSP auxiliary data offset");
_Static_assert(sizeof(Fp2MssSleepDspVitals) == FP2_MSS_SLEEP_DSP_VITALS_SIZE, "DSP result size");
_Static_assert(sizeof(Fp2MssSleepVitals) == 12, "sleep vital report record size");

enum {
    QUERY = FP2_WIRE_QUERY,
    REPORT = FP2_WIRE_REPORT,
    BYTE = FP2_VALUE_BYTE,
    WORD = FP2_VALUE_WORD,
    OCTETS = FP2_VALUE_OCTETS,
    SOFTWARE_VERSION = FP2_ATTR_SOFTWARE_VERSION,
    TARGETS = FP2_ATTR_TARGET_SNAPSHOT,
    SETTINGS_QUERY = FP2_ATTR_SENSOR_ORIENTATION,
    SLEEP_STATE = FP2_ATTR_SLEEP_STATE,
    SLEEP_PRESENCE = FP2_ATTR_SLEEP_PRESENCE,
    BED_IN_OUT = FP2_ATTR_BED_IN_OUT,
    SLEEP_EVENT = FP2_ATTR_SLEEP_EVENT,
    VERSION_INTERVAL = 15,
    SETTINGS_QUERY_INTERVAL = 450,
    TARGET_INTERVAL = 16,
    VITAL_INTERVAL = 91,
    STAGE_HOLDOVER_LIMIT = 16,
};

bool fp2_mss_sleep_decode_dsp_vitals(Fp2MssSleepDspVitals *vitals, const void *buffer, size_t size) {
    if (size < FP2_MSS_SLEEP_DSP_VITALS_SIZE) {
        return false;
    }
    memcpy(vitals, buffer, sizeof(*vitals));
    return true;
}

static float update_breath_rate(Fp2MssSleepBreathHistory *history, uint32_t frame_number,
                                float rate) {
    if (frame_number % 15 == 0) {
        history->samples[history->next] = rate;
        history->next = (history->next + 1) % FP2_MSS_SLEEP_BREATH_HISTORY;

        float sum = 0.0f;
        unsigned count = 0;
        for (size_t i = 0; i < FP2_MSS_SLEEP_BREATH_HISTORY; ++i) {
            if (history->samples[i] > 0.0f) {
                sum += history->samples[i];
                ++count;
            }
        }
        if (count != 0) {
            history->value = sum / (float)count;
        }
    }
    if ((double)history->value < 1e-6) {
        history->value = rate;
    }
    return history->value;
}

static uint8_t rate_byte(float rate) {
    // VCVT.U32 truncates toward zero and saturates before STRB takes the low byte.
    if (!(rate > 0.0f)) {
        return 0;
    }
    if (rate >= 0x1p32f) {
        return UINT8_MAX;
    }
    return (uint8_t)(uint32_t)rate;
}

Fp2MssSleepVitals fp2_mss_sleep_vitals(Fp2MssSleepBreathHistory *history, uint32_t frame_number,
                                     uint8_t target_id, float heart_rate, float breath_rate,
                                     uint8_t count, uint8_t motion, uint8_t stage) {
    return (Fp2MssSleepVitals){
        .target_id = target_id,
        .heart_rate = rate_byte(heart_rate),
        .breath_rate = rate_byte(update_breath_rate(history, frame_number, breath_rate)),
        .count = count,
        .motion = motion,
        .stage = stage,
    };
}

static void absent_vitals(Fp2MssSleepVitals *vitals) {
    vitals->heart_rate = 0;
    vitals->heart_confidence = 100;
    vitals->breath_rate = 0;
    vitals->breath_confidence = 100;
}

void fp2_mss_sleep_vitals_payload(uint8_t payload[FP2_MSS_SLEEP_VITALS_PAYLOAD_SIZE],
                                  const Fp2MssSleepVitals *vitals) {
    Fp2MssSleepVitals record = *vitals;
    if (record.stage == 0) {
        absent_vitals(&record);
    }
    const uint8_t header[] = {
        FP2_MSS_SLEEP_VITALS_ATTRIBUTE >> 8, FP2_MSS_SLEEP_VITALS_ATTRIBUTE & 0xff,
        OCTETS, 0, sizeof(record),
    };
    memcpy(payload, header, sizeof(header));
    memcpy(payload + sizeof(header), &record, sizeof(record));
}

static void report_byte(Fp2MssSleepReportEmit emit, void *context, uint16_t attribute, uint8_t value) {
    const uint8_t payload[] = {(uint8_t)(attribute >> 8), (uint8_t)attribute, BYTE, value};
    emit(context, REPORT, payload, sizeof(payload));
}

static void report_word(Fp2MssSleepReportEmit emit, void *context, uint16_t attribute, uint16_t value) {
    const uint8_t payload[] = {(uint8_t)(attribute >> 8), (uint8_t)attribute, WORD, (uint8_t)(value >> 8), (uint8_t)value};
    emit(context, REPORT, payload, sizeof(payload));
}

static void report_sleep_state(Fp2MssSleepReportState *state, Fp2MssSleepReportEmit emit,
                                void *context, uint8_t value) {
    state->sleep_state = value;
    report_byte(emit, context, SLEEP_STATE, value);
}

static void report_sleep_event(Fp2MssSleepReportState *state, Fp2MssSleepReportEmit emit,
                                void *context, uint8_t value) {
    report_sleep_state(state, emit, context, value);
    state->event = value;
    report_byte(emit, context, SLEEP_EVENT, value);
}

static void report_presence(Fp2MssSleepReportState *state, Fp2MssSleepReportEmit emit,
                             void *context, uint8_t value) {
    state->presence = value;
    report_byte(emit, context, SLEEP_PRESENCE, value);
}

static void report_empty_targets(Fp2MssSleepReportEmit emit, void *context) {
    const uint8_t payload[] = {TARGETS >> 8, TARGETS & 0xff, OCTETS, 0, 1, 0};
    emit(context, REPORT, payload, sizeof(payload));
}

static uint16_t target_coordinate(float distance) {
    const float scaled = distance * 100.0f;
    if (scaled != scaled || scaled <= -0x1p31f) {
        return 0;
    }
    if (scaled >= 0x1p31f) {
        return UINT16_MAX;
    }
    return (uint16_t)(int32_t)scaled;
}

static void report_target(const Fp2MssSleepReportSettings *settings, const Fp2MssSleepReportFrame *frame,
                          Fp2MssSleepReportEmit emit, void *context) {
    float x = frame->target_x;
    if (settings->installation_orientation == 1 ||
        (settings->installation_orientation == 2 &&
         (settings->room_placement == 4 || settings->room_placement == 7))) {
        x = -x;
    }
    const float quarter_width = 0.25f * ((float)settings->bed_width_centimeters / 100.0f);
    if (settings->sleep_zone_mount == 1) {
        x += quarter_width;
    } else if (settings->sleep_zone_mount == 2) {
        x -= quarter_width;
    }
    const uint16_t x_bits = target_coordinate(x);
    const uint16_t signed_y = target_coordinate(frame->target_y);
    const uint16_t y_bits = signed_y <= INT16_MAX ? signed_y : 0;
    const uint8_t payload[20] = {
        TARGETS >> 8, TARGETS & 0xff, OCTETS, 0, 15, 1, frame->target_id,
        (uint8_t)(x_bits >> 8), (uint8_t)x_bits, (uint8_t)(y_bits >> 8), (uint8_t)y_bits,
    };
    emit(context, REPORT, payload, sizeof(payload));
}

static void report_vitals_if_due(Fp2MssSleepReportState *state, bool present, Fp2MssSleepVitals *vitals,
                                 Fp2MssSleepReportEmit emit, void *context) {
    const uint8_t previous = state->previous_stage;
    const bool arriving = previous != 1 && vitals->stage == 1;
    const bool leaving = previous != 0 && vitals->stage == 0;
    const bool breath_changed = (vitals->breath_rate == 0) != (state->previous_breath_rate == 0);
    if (state->vital_frames < VITAL_INTERVAL && !arriving && !leaving && !(present && breath_changed)) {
        return;
    }
    state->vital_frames = 0;
    if (!present && !arriving && !leaving) {
        return;
    }

    bool suppress = false;
    if (arriving) {
        if (state->holdover_frames == 0) {
            report_presence(state, emit, context, 1);
            state->entered_bed = true;
        } else {
            suppress = true;
            state->entered_bed = false;
            vitals->stage = 2;
        }
        state->holdover_frames = 1;
    } else if (state->entered_bed && vitals->stage == 2) {
        report_sleep_state(state, emit, context, 1);
        state->entered_bed = false;
    }

    if (previous > 2 && vitals->stage == 0 && state->sleep_state != 1) {
        *vitals = state->previous_vitals;
        vitals->stage = 2;
        report_sleep_event(state, emit, context, 1);
    }
    if (previous == 2 && vitals->stage == 0) {
        if (state->holdover_frames == 0) {
            if (state->sleep_state != 0) {
                report_sleep_state(state, emit, context, 0);
            }
            report_presence(state, emit, context, 0);
            report_empty_targets(emit, context);
            state->entered_bed = false;
        } else if (state->holdover_frames < STAGE_HOLDOVER_LIMIT) {
            // Repeat the cached report while the classifier drops out of stage 2.
            *vitals = state->previous_vitals;
            vitals->stage = 2;
            ++state->holdover_frames;
        } else {
            report_presence(state, emit, context, 0);
            report_empty_targets(emit, context);
            if (state->sleep_state != 0) {
                report_sleep_state(state, emit, context, 0);
            }
            state->entered_bed = false;
            state->holdover_frames = 0;
        }
    }
    if (!suppress && state->holdover_frames < 2) {
        uint8_t payload[FP2_MSS_SLEEP_VITALS_PAYLOAD_SIZE];
        fp2_mss_sleep_vitals_payload(payload, vitals);
        if (vitals->stage == 0) {
            absent_vitals(vitals);
        }
        emit(context, REPORT, payload, sizeof(payload));
    }
}

void fp2_mss_sleep_report_frame(Fp2MssSleepReportState *state,
                                const Fp2MssSleepReportSettings *settings,
                                const Fp2MssSleepReportFrame *frame,
                                Fp2MssSleepReportEmit emit, void *context) {
    ++state->frames;
    ++state->target_frames;
    ++state->vital_frames;
    if (++state->version_frames % VERSION_INTERVAL == 0) {
        report_word(emit, context, SOFTWARE_VERSION, settings->software_version);
    }
    if (state->version_frames >= SETTINGS_QUERY_INTERVAL) {
        const uint8_t payload[] = {SETTINGS_QUERY >> 8, SETTINGS_QUERY & 0xff};
        state->version_frames = 0;
        emit(context, QUERY, payload, sizeof(payload));
    }

    Fp2MssSleepVitals vitals = frame->vitals;
    const bool target = frame->target_present && !settings->configuring_bed;
    const uint8_t in_bed = target ? frame->in_bed : 1;
    if ((in_bed == 0 && state->previous_in_bed != 0) ||
        (in_bed == 1 && state->previous_in_bed != 1)) {
        report_byte(emit, context, BED_IN_OUT, in_bed);
    }
    state->previous_in_bed = in_bed;

    if (settings->configuring_bed) {
        vitals.stage = 0;
    }
    if (settings->target_reports && state->target_frames >= TARGET_INTERVAL) {
        state->target_frames = 0;
        if (target) {
            report_target(settings, frame, emit, context);
        }
    }

    report_vitals_if_due(state, target, &vitals, emit, context);
    if (target && state->previous_stage == 2 && vitals.stage > 2 && state->sleep_state != 2) {
        report_sleep_event(state, emit, context, 2);
    }
    if (target && state->previous_stage > 2 && vitals.stage == 2 && state->sleep_state != 1) {
        report_sleep_event(state, emit, context, 1);
    }
    state->previous_stage = vitals.stage;
    state->previous_breath_rate = vitals.breath_rate;
    state->previous_vitals = vitals;
}


void fp2_mss_sleep_report_unacquired(Fp2MssSleepReportEmit emit, void *context, bool targets) {
    report_byte(emit, context, SLEEP_PRESENCE, 0);
    report_byte(emit, context, BED_IN_OUT, 1);
    report_byte(emit, context, SLEEP_STATE, 0);
    if (targets) report_empty_targets(emit, context);
    // Absence has confidence zero.
    // Stage0 lets the bridge distinguish fresh reported absence from silence.
    uint8_t payload[FP2_MSS_SLEEP_VITALS_PAYLOAD_SIZE] = {
        FP2_MSS_SLEEP_VITALS_ATTRIBUTE >> 8, FP2_MSS_SLEEP_VITALS_ATTRIBUTE & 255,
        OCTETS, 0, sizeof(Fp2MssSleepVitals),
    };
    emit(context, REPORT, payload, sizeof(payload));
}
