#ifndef FP2_DSS_SLEEP_RESULT_H
#define FP2_DSS_SLEEP_RESULT_H

#include "mailbox_port.h"
#include "radar_sleep_vitals.h"

#include "radar_sleep_result.h"

// Each address is in the DSP view of shared memory.
void fp2_dss_sleep_encode_result(uint8_t payload[FP2_DSS_SLEEP_RESULT_BYTES],
                                  const Fp2DssSleepResult *result);

// Decode a mode 9 descriptor received on DPM channel 6. The caller
// translates the three DSP addresses before reading their buffers.
bool fp2_mss_sleep_decode_result(Fp2DssSleepResult *result, const uint8_t *payload, size_t size);

// Publish descriptor and buffers through the mode 9 result channel. Retry
// when the mailbox is occupied. DPM cooperative mode uses the mailbox
// acknowledgment, with no separate application-level ACK.
bool fp2_dss_sleep_publish_result(Fp2RadarMailbox *mailbox, const Fp2DssSleepResult *result);

#endif
