#ifndef FP2_RADAR_MSS_SLEEP_SENSOR_H
#define FP2_RADAR_MSS_SLEEP_SENSOR_H

#include "mss_sensor.h"
#include "mss_sleep_dpm_config.h"
#include "mss_sleep_frame.h"
#include "dss_sleep_result.h"

typedef void (*Fp2MssSleepFrameReceiver)(void *context, const Fp2DssSleepResult *result);

typedef struct {
    Fp2MssRf rf;
    Fp2RadarMailbox dsp;
    Fp2MssSleepDpm dpm;
    Fp2MssSleepDpmConfig config;
    Fp2MssSleepRangeFrame acquisition;
    Fp2MssSleepFrameReceiver receive;
    void *receive_context;
    uint32_t step_started_ms;
    unsigned step;
    bool range_configured;
    bool frame_outstanding;
    bool run_requested;
} Fp2MssSleepSensor;

void fp2_mss_sleep_sensor_init(Fp2MssSleepSensor *sensor, Fp2MssSleepFrameReceiver receive,
                               void *context, uint32_t now_ms);
Fp2MssSensorStatus fp2_mss_sleep_sensor_poll(Fp2MssSleepSensor *sensor, uint32_t now_ms);

#endif
