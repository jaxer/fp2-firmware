#include "mss_sensor.h"
#include "mss_fall_setup.h"
#include "mss_flash.h"
#include "mss_soc.h"

#include <string.h>
#ifdef FP2_RADAR_CAPTURE
#include "radar_capture_events.h"
#endif

enum {
    WAIT_RADIO_CLOCK,
    WAIT_DSP_POWER,
    BOOT_RADIO,
    WAIT_DSP_MAILBOX,
    SEND_RESTORED_SENSITIVITY,
    LOAD_FALL_MODEL,
    SEND_PHASE,
    SEND_SENSITIVITY,
    SEND_GEOMETRY,
    OPEN_RADIO,
    OPEN_DSP,
    CONFIGURE_RADIO,
    CONFIGURE_DSP,
    FINISH_DSP_CONFIG,
    WAIT_FOR_START,
    ARM_DSP,
    START_RADIO,
    STREAMING,
    STOP_RADIO,
    STOP_DSP,
    FINISH_STOP,
    SENSOR_FAILURE,
    BOOT_WAIT_MS = 5000,
    DSP_MESSAGE_WAIT_MS = 1000,
};

static void enter(Fp2MssSensor *sensor, unsigned step, uint32_t now_ms) {
    sensor->step = step;
    sensor->step_started_ms = now_ms;
}

static void init_sensor(Fp2MssSensor *sensor, uint8_t sensitivity, void *context, uint32_t now_ms) {
    fp2_mss_soc_release_bss();
    fp2_radar_mailbox_init(&sensor->dsp, FP2_RADAR_MSS);
    sensor->receive_context = context;
    sensor->sensitivity = sensitivity;
    sensor->run_requested = true;
    sensor->point_ack_pending = false;
    enter(sensor, WAIT_RADIO_CLOCK, now_ms);
}

void fp2_mss_sensor_init(Fp2MssSensor *sensor, const uint8_t *phase, size_t phase_size,
                         uint8_t sensitivity, Fp2MssPointReceiver receiver, void *context,
                         uint32_t now_ms) {
    init_sensor(sensor, sensitivity, context, now_ms);
    sensor->fall_mode = false;
    fp2_radar_load_phase_record(phase, phase_size, &sensor->phase);
    sensor->receive_points = receiver;
}

void fp2_mss_sensor_init_fall(Fp2MssSensor *sensor, uint8_t sensitivity, bool restored_settings,
                              Fp2MssFallFrameReceiver receiver, void *context, uint32_t now_ms) {
    init_sensor(sensor, sensitivity, context, now_ms);
    sensor->fall_mode = true;
    sensor->restored_settings = restored_settings;
    sensor->fall_frame = (Fp2RadarFallFrameMessage){0};
    sensor->receive_fall_frame = receiver;
}

bool fp2_mss_sensor_fall_setup_sent(const Fp2MssSensor *sensor) {
    return sensor->fall_mode && sensor->step >= SEND_GEOMETRY && sensor->step < SENSOR_FAILURE;
}

void fp2_mss_sensor_request_run(Fp2MssSensor *sensor, bool running) {
    sensor->run_requested = running;
}

void fp2_mss_sensor_set_sensitivity(Fp2MssSensor *sensor, uint8_t sensitivity) {
    sensor->sensitivity = sensitivity;
}

static bool send_sensitivity(Fp2MssSensor *sensor) {
    uint8_t message[FP2_RADAR_FALL_MAILBOX_BYTES];
    size_t size = FP2_RADAR_MAILBOX_BYTES;
    if (sensor->fall_mode) {
        fp2_mss_fall_encode_sensitivity(message, sensor->sensitivity);
        size = FP2_RADAR_FALL_MAILBOX_BYTES;
    } else {
        fp2_radar_encode_sensitivity(message, sensor->sensitivity);
    }
    if (!fp2_radar_mailbox_send(&sensor->dsp, FP2_RADAR_POINT_CHANNEL, message, size)) {
        return false;
    }
    sensor->sent_sensitivity = sensor->sensitivity;
    return true;
}

static bool send_setup(Fp2MssSensor *sensor) {
    if (sensor->step == SEND_SENSITIVITY) {
        return send_sensitivity(sensor);
    }

    uint8_t message[FP2_RADAR_FALL_MAILBOX_BYTES];
    size_t size = FP2_RADAR_MAILBOX_BYTES;
    if (sensor->fall_mode) {
        if (sensor->step == SEND_PHASE) {
            fp2_mss_fall_encode_calibration(message);
        } else {
            fp2_mss_fall_encode_geometry(message);
        }
        size = FP2_RADAR_FALL_MAILBOX_BYTES;
    } else if (sensor->step == SEND_PHASE) {
        fp2_radar_encode_calibration(message, &sensor->phase);
    } else {
        fp2_radar_encode_geometry(message, &fp2_radar_normal_geometry);
    }
    return fp2_radar_mailbox_send(&sensor->dsp, FP2_RADAR_POINT_CHANNEL, message, size);
}

static bool send_control(Fp2MssSensor *sensor, Fp2DssControl control) {
    uint8_t message[FP2_DSS_CONTROL_BYTES];
    const size_t size = fp2_mss_rf_dss_control(message, control);
    return fp2_radar_mailbox_send(&sensor->dsp, FP2_DSS_CONTROL_CHANNEL, message, size);
}

static bool receive_frame(Fp2MssSensor *sensor, const uint8_t *message, size_t size) {
    Fp2RadarPointSpan span;
    if (sensor->fall_mode) {
        static const uint8_t empty_frame_opcode[] = {0x03, 0x01, 0xed, 0xfe};
        if (size == FP2_RADAR_FALL_MAILBOX_BYTES &&
            memcmp(message, empty_frame_opcode, sizeof(empty_frame_opcode)) == 0) {
            return true;
        }
        Fp2RadarFallFrameMessage *const frame = &sensor->fall_frame;
        if (!fp2_radar_decode_fall_frame(message, size, frame)) {
            return false;
        }
        if (sensor->receive_fall_frame && fp2_radar_point_span(&frame->cloud, &span)) {
            sensor->receive_fall_frame(sensor->receive_context, frame,
                                       (const Fp2RadarPoint *)(uintptr_t)span.mss_address);
        }
        return true;
    }

    Fp2RadarFrameDescriptor frame;
    if (!fp2_radar_decode_frame(message, size, &frame)) {
        return false;
    }
    if (sensor->receive_points && fp2_radar_point_span(&frame, &span)) {
        sensor->receive_points(sensor->receive_context, &frame,
                               (const Fp2RadarPoint *)(uintptr_t)span.mss_address);
    }
    return true;
}

static void receive_point_frame(Fp2MssSensor *sensor) {
    uint8_t channel;
    if (!sensor->point_ack_pending && fp2_radar_mailbox_next_channel(&sensor->dsp, &channel)) {
#ifdef FP2_RADAR_CAPTURE
        if (channel == FP2_CAPTURE_CHANNEL) {
            Fp2RadarCaptureRequest request;
            if (fp2_radar_mailbox_receive(&sensor->dsp, (uint8_t *)&request, sizeof(request))) {
                fp2_mss_capture_receive(&request);
            }
            return;
        }
#endif
        uint8_t message[FP2_RADAR_FALL_MAILBOX_BYTES];
        const size_t frame_size = sensor->fall_mode ? FP2_RADAR_FALL_MAILBOX_BYTES : FP2_RADAR_MAILBOX_BYTES;
        const size_t size = channel == FP2_RADAR_POINT_CHANNEL ? frame_size : 1;
        sensor->point_ack_pending = fp2_radar_mailbox_receive(&sensor->dsp, message, size) &&
                                    receive_frame(sensor, message, size);
    }
    if (sensor->point_ack_pending) {
        const bool acknowledged = sensor->fall_mode ? fp2_radar_mailbox_acknowledge_fall_frame(&sensor->dsp)
                                                    : fp2_radar_mailbox_acknowledge_frame(&sensor->dsp);
        sensor->point_ack_pending = !acknowledged;
    }
}

static Fp2MssSensorStatus status(const Fp2MssSensor *sensor) {
    switch (sensor->step) {
    case STREAMING:
        return FP2_MSS_SENSOR_RUNNING;
    case STOP_RADIO:
    case STOP_DSP:
    case FINISH_STOP:
        return FP2_MSS_SENSOR_STOPPING;
    case WAIT_FOR_START:
        return FP2_MSS_SENSOR_STOPPED;
    case SENSOR_FAILURE:
        return FP2_MSS_SENSOR_FAILED;
    default:
        return FP2_MSS_SENSOR_STARTING;
    }
}

Fp2MssSensorStatus fp2_mss_sensor_poll(Fp2MssSensor *sensor, uint32_t now_ms) {
    const unsigned step = sensor->step;
    unsigned next = step;
    uint32_t timeout = DSP_MESSAGE_WAIT_MS;
    Fp2MssRfStatus rf = FP2_MSS_RF_BOOTING;
    if (step >= BOOT_RADIO && step < SENSOR_FAILURE) {
        rf = fp2_mss_rf_poll(&sensor->rf, now_ms);
        if (rf == FP2_MSS_RF_FAILED) {
            enter(sensor, SENSOR_FAILURE, now_ms);
            return FP2_MSS_SENSOR_FAILED;
        }
    }
    if (step >= FINISH_DSP_CONFIG && step < SENSOR_FAILURE) {
        receive_point_frame(sensor);
    }

    switch (step) {
    case WAIT_RADIO_CLOCK:
        timeout = BOOT_WAIT_MS;
        if (fp2_mss_soc_radio_clock_ready()) {
            fp2_mss_soc_release_dss();
            next = WAIT_DSP_POWER;
        }
        break;
    case WAIT_DSP_POWER:
        timeout = BOOT_WAIT_MS;
        if (fp2_mss_soc_finish_dss_release()) {
            fp2_mss_rf_init(&sensor->rf, now_ms);
            next = BOOT_RADIO;
        }
        break;
    case BOOT_RADIO:
        timeout = 0;
        if (rf == FP2_MSS_RF_READY) {
            next = WAIT_DSP_MAILBOX;
        }
        break;
    case WAIT_DSP_MAILBOX:
        timeout = BOOT_WAIT_MS;
        if (fp2_mss_soc_dss_ready()) {
            if (sensor->fall_mode) {
                next = sensor->restored_settings ? SEND_RESTORED_SENSITIVITY : LOAD_FALL_MODEL;
            } else {
                next = SEND_PHASE;
            }
        }
        break;
    case SEND_RESTORED_SENSITIVITY:
        if (send_sensitivity(sensor)) {
            next = LOAD_FALL_MODEL;
        }
        break;
    case LOAD_FALL_MODEL:
        next = fp2_mss_flash_load_fall_model() ? SEND_PHASE : SENSOR_FAILURE;
        break;
    case SEND_PHASE:
    case SEND_SENSITIVITY:
    case SEND_GEOMETRY:
        if (send_setup(sensor)) {
            next = step + 1;
            if (next == OPEN_RADIO) {
                fp2_mss_rf_open(&sensor->rf, now_ms);
            }
        }
        break;
    case OPEN_RADIO:
        timeout = 0;
        if (rf == FP2_MSS_RF_OPEN) {
            next = OPEN_DSP;
        }
        break;
    case OPEN_DSP:
        if (send_control(sensor, FP2_DSS_CONTROL_OPEN)) {
            fp2_mss_rf_configure(&sensor->rf, now_ms);
            next = CONFIGURE_RADIO;
        }
        break;
    case CONFIGURE_RADIO:
        timeout = 0;
        if (rf == FP2_MSS_RF_CONFIGURED) {
            next = CONFIGURE_DSP;
        }
        break;
    case CONFIGURE_DSP:
        if (send_control(sensor, FP2_DSS_CONTROL_CONFIGURE)) {
            next = FINISH_DSP_CONFIG;
        }
        break;
    case FINISH_DSP_CONFIG:
        if (fp2_radar_mailbox_sent(&sensor->dsp)) {
            next = WAIT_FOR_START;
        }
        break;
    case WAIT_FOR_START:
        timeout = 0;
        if (sensor->run_requested && send_control(sensor, FP2_DSS_CONTROL_START)) {
            next = ARM_DSP;
        }
        break;
    case ARM_DSP:
        if (fp2_radar_mailbox_sent(&sensor->dsp) && !sensor->point_ack_pending) {
            fp2_mss_rf_start(&sensor->rf, now_ms);
            next = START_RADIO;
        }
        break;
    case START_RADIO:
        timeout = 0;
        if (rf == FP2_MSS_RF_RUNNING) {
            next = STREAMING;
        }
        break;
    case STREAMING:
        timeout = 0;
        if (!sensor->run_requested) {
            if (fp2_mss_rf_stop(&sensor->rf, now_ms)) {
                next = STOP_RADIO;
            }
        } else if (!sensor->point_ack_pending && sensor->sent_sensitivity != sensor->sensitivity) {
            send_sensitivity(sensor);
        }
        break;
    case STOP_RADIO:
        timeout = 0;
        if (rf == FP2_MSS_RF_CONFIGURED) {
            next = STOP_DSP;
        }
        break;
    case STOP_DSP:
        if (send_control(sensor, FP2_DSS_CONTROL_STOP)) {
            next = FINISH_STOP;
        }
        break;
    case FINISH_STOP:
        if (fp2_radar_mailbox_sent(&sensor->dsp) && !sensor->point_ack_pending) {
            next = WAIT_FOR_START;
        }
        break;
    default:
        break;
    }
    if (next != step) {
        enter(sensor, next, now_ms);
    } else if (timeout != 0 && now_ms - sensor->step_started_ms >= timeout) {
        enter(sensor, SENSOR_FAILURE, now_ms);
    }
    return status(sensor);
}
