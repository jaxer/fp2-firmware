#ifndef FP2_SLEEP_DPM_H
#define FP2_SLEEP_DPM_H

#include "sleep_dpm_wire.h"

#define FP2_SLEEP_DPM_MSS_SPARE1 UINT32_C(0xffffe1f0)
#define FP2_SLEEP_DPM_DSS_SPARE1 UINT32_C(0x05ffe1f0)

// Use the local TOP_RCM_SPARE1 alias. DPM synchronization is independent
// of the RF readiness bit in the same register.
void fp2_sleep_dpm_signal(volatile uint32_t *spare1, Fp2RadarCore core);
bool fp2_sleep_dpm_peer_ready(const volatile uint32_t *spare1, Fp2RadarCore core);

// These codecs carry mode 9 cold configuration and lifecycle messages.
// The request data view points into the caller's packet after decoding.
size_t fp2_sleep_dpm_encode_request(uint8_t packet[FP2_SLEEP_DPM_RESPONSE_BYTES],
                                   const Fp2SleepDpmRequest *request);
bool fp2_sleep_dpm_decode_request(Fp2SleepDpmRequest *request, const uint8_t *packet, size_t size);
bool fp2_sleep_dpm_encode_response(uint8_t packet[FP2_SLEEP_DPM_RESPONSE_BYTES],
                                    const Fp2SleepDpmResponse *response);
bool fp2_sleep_dpm_decode_response(Fp2SleepDpmResponse *response, const uint8_t *packet, size_t size);
bool fp2_dss_sleep_dpm_reply(Fp2RadarMailbox *mailbox, const Fp2SleepDpmRequest *request,
                             int32_t status);

// Write/check the first 24 bytes of command 100 after the DSP settings have
// been built. Fine motion reserves both halves of the shared L3 arena.
void fp2_sleep_dpm_set_subframe_memory(uint8_t data[FP2_SLEEP_DPM_DSS_SUBFRAME_BYTES]);
bool fp2_sleep_dpm_has_subframe_memory(const uint8_t data[FP2_SLEEP_DPM_DSS_SUBFRAME_BYTES]);

typedef enum {
    FP2_MSS_SLEEP_DPM_SYNC,
    FP2_MSS_SLEEP_DPM_DSS_COMMON,
    FP2_MSS_SLEEP_DPM_MSS_COMMON,
    FP2_MSS_SLEEP_DPM_MSS_RANGE,
    FP2_MSS_SLEEP_DPM_DSS_SUBFRAME,
    FP2_MSS_SLEEP_DPM_MSS_TRACKER,
    FP2_MSS_SLEEP_DPM_CONFIGURED,
    FP2_MSS_SLEEP_DPM_STARTING,
    FP2_MSS_SLEEP_DPM_RUNNING,
    FP2_MSS_SLEEP_DPM_STOPPING,
    FP2_MSS_SLEEP_DPM_STOPPED,
    FP2_MSS_SLEEP_DPM_FAILED,
} Fp2MssSleepDpmStage;

typedef struct {
    Fp2MssSleepDpmStage stage;
    int32_t status;
    bool local_response_sent;
    bool relay_sent;
} Fp2MssSleepDpm;

// Begin with a zeroed state. Signal local readiness before polling the DSP.
bool fp2_mss_sleep_dpm_sync(Fp2MssSleepDpm *state, const volatile uint32_t *spare1);
bool fp2_mss_sleep_dpm_start(Fp2MssSleepDpm *state);
bool fp2_mss_sleep_dpm_stop(Fp2MssSleepDpm *state);

// Supply the current stage's range, DSP subframe or tracker configuration,
// after its local handler has run where applicable. Supply zero bytes for
// common and lifecycle stages. Keep payload and status stable until the
// stage advances. The task that owns the mailbox retries on backpressure.
// Start RF when stage becomes RUNNING after the DSP start response.
bool fp2_mss_sleep_dpm_send(Fp2MssSleepDpm *state, Fp2RadarMailbox *mailbox,
                            const uint8_t *payload, size_t size, int32_t local_status);

// Consume the DPM responses read from channel 6. The same channel carries
// range and vital results, which the caller dispatches to their own handlers.
bool fp2_mss_sleep_dpm_accept(Fp2MssSleepDpm *state, const uint8_t *packet, size_t size);

#endif
