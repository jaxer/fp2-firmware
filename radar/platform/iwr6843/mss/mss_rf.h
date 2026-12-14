#ifndef FP2_RADAR_MSS_RF_H
#define FP2_RADAR_MSS_RF_H

#include "dss_control.h"
#include "mss_bss.h"

enum { FP2_MSS_NORMAL_FRAME_MS = 100 };

typedef enum {
    FP2_MSS_RF_BOOTING,
    FP2_MSS_RF_READY,
    FP2_MSS_RF_OPENING,
    FP2_MSS_RF_OPEN,
    FP2_MSS_RF_CONFIGURING,
    FP2_MSS_RF_CONFIGURED,
    FP2_MSS_RF_STARTING,
    FP2_MSS_RF_RUNNING,
    FP2_MSS_RF_STOPPING,
    FP2_MSS_RF_FAILED,
} Fp2MssRfStatus;

typedef struct {
    Fp2MssBss radio;
    Fp2MssRfStatus status;
    uint32_t step_started_ms;
    unsigned command;
    unsigned attempts;
    bool acknowledged;
    bool calibration_complete;
    bool sleep_waveform;
    bool frame_ended;
    bool temperature_busy;
    bool temperature_ready;
    uint16_t temperature_word;
    Fp2BssResult retry_reason;
} Fp2MssRf;

#if defined(FP2_RADAR_BENCH) && defined(FP2_RADAR_SLEEP_APP)
// Diagnostic storage exists only in sleep timing builds. Keep the last error
// and four async events across subsequent successful commands.
typedef struct {
    uint32_t message, subblock, status0, status1;
} Fp2MssSleepRfEvent;
typedef struct {
    uint32_t tx_message, tx_subblock, rx_result, rx_message, rx_subblock;
    uint32_t rx_status0, rx_status1, errors;
    Fp2MssSleepRfEvent error;
    uint32_t async_count, initial_calibration, runtime_calibration;
    Fp2MssSleepRfEvent events[4]; // Chronological modulo async_count.
} Fp2MssSleepRfTrace;
extern Fp2MssSleepRfTrace fp2_mss_sleep_rf_trace;
#endif

// Call after requesting release of the radio subsystem from reset. Polling
// waits for the ROM to report ready before querying the firmware version.
void fp2_mss_rf_init(Fp2MssRf *rf, uint32_t now_ms);
// Select mode 9's BPM waveform for the same radio transport. The mode 9
// application must be compiled with FP2_RADAR_SLEEP_APP (device-side RF setup).
void fp2_mss_rf_init_sleep(Fp2MssRf *rf, uint32_t now_ms);
Fp2MssRfStatus fp2_mss_rf_poll(Fp2MssRf *rf, uint32_t now_ms);

bool fp2_mss_rf_open(Fp2MssRf *rf, uint32_t now_ms);
// Request waveform programming after sending the DSP open envelope.
bool fp2_mss_rf_configure(Fp2MssRf *rf, uint32_t now_ms);
// Request start after configuring the DSP and arming ADC capture.
bool fp2_mss_rf_start(Fp2MssRf *rf, uint32_t now_ms);
bool fp2_mss_rf_stop(Fp2MssRf *rf, uint32_t now_ms);
// Take the result once. Failed readings leave the radio running.
bool fp2_mss_rf_request_temperature(Fp2MssRf *rf, uint32_t now_ms);
bool fp2_mss_rf_take_temperature(Fp2MssRf *rf, uint16_t *value);

// Encode the DSP control envelope for the same normal waveform as the BSS.
size_t fp2_mss_rf_dss_control(uint8_t message[FP2_DSS_CONTROL_BYTES], Fp2DssControl control);

#endif
