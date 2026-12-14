#ifndef FP2_RADAR_MSS_SENSOR_H
#define FP2_RADAR_MSS_SENSOR_H

#include "mss_rf.h"
#include "radar_antenna.h"

// The DSP owns the shared points. The receiver may read them during this
// callback. The sensor acknowledges the frame once the callback returns.
typedef void (*Fp2MssPointReceiver)(void *context, const Fp2RadarFrameDescriptor *frame,
                                    const Fp2RadarPoint *points);
typedef void (*Fp2MssFallFrameReceiver)(void *context, const Fp2RadarFallFrameMessage *frame,
                                        const Fp2RadarPoint *points);

typedef enum {
    FP2_MSS_SENSOR_STARTING,
    FP2_MSS_SENSOR_RUNNING,
    FP2_MSS_SENSOR_STOPPING,
    FP2_MSS_SENSOR_STOPPED,
    FP2_MSS_SENSOR_FAILED,
} Fp2MssSensorStatus;

typedef struct {
    Fp2MssRf rf;
    Fp2RadarMailbox dsp;
    union {
        Fp2RadarPhaseCalibration phase;
        Fp2RadarFallFrameMessage fall_frame;
    };
    union {
        Fp2MssPointReceiver receive_points;
        Fp2MssFallFrameReceiver receive_fall_frame;
    };
    void *receive_context;
    uint32_t step_started_ms;
    unsigned step;
    uint8_t sensitivity;
    uint8_t sent_sensitivity;
    bool fall_mode;
    bool restored_settings;
    bool run_requested;
    bool point_ack_pending;
} Fp2MssSensor;

// The phase data is copied during initialization. Use the same task for
// polling and start/stop requests. Time is a wrapping millisecond counter.
void fp2_mss_sensor_init(Fp2MssSensor *sensor, const uint8_t *phase, size_t phase_size,
                         uint8_t sensitivity, Fp2MssPointReceiver receiver, void *context,
                         uint32_t now_ms);
// Initialize a cold mode 8 pair. The source DSS must publish readiness after
// using shared L3 for startup. A valid restored record sends sensitivity early.
void fp2_mss_sensor_init_fall(Fp2MssSensor *sensor, uint8_t sensitivity, bool restored_settings,
                              Fp2MssFallFrameReceiver receiver, void *context, uint32_t now_ms);
// The app can queue its startup UART queries after calibration and sensitivity.
bool fp2_mss_sensor_fall_setup_sent(const Fp2MssSensor *sensor);
void fp2_mss_sensor_request_run(Fp2MssSensor *sensor, bool running);
void fp2_mss_sensor_set_sensitivity(Fp2MssSensor *sensor, uint8_t sensitivity);
Fp2MssSensorStatus fp2_mss_sensor_poll(Fp2MssSensor *sensor, uint32_t now_ms);

#endif
