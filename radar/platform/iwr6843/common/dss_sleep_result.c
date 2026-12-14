#include "mailbox_port.h"
#include "dss_sleep_result.h"

enum {
    DPM_RESULT_MESSAGE = 7,
    DPM_RESULT_TYPE = 1,
    DPM_RESULT_BODY_BYTES = 28,
    DPM_RESULT_REQUEST_ACK = 1,
};

#define DPM_DSS_INSTANCE UINT32_C(0xdeeddeed)

static uint32_t read_le32(const uint8_t *data) {
    return (uint32_t)data[0] | (uint32_t)data[1] << 8 |
           (uint32_t)data[2] << 16 | (uint32_t)data[3] << 24;
}

void fp2_dss_sleep_encode_result(uint8_t payload[FP2_DSS_SLEEP_RESULT_BYTES],
                                  const Fp2DssSleepResult *result) {
    const uint32_t words[] = {
        DPM_RESULT_MESSAGE, DPM_RESULT_TYPE, DPM_DSS_INSTANCE, DPM_RESULT_BODY_BYTES,
        DPM_RESULT_REQUEST_ACK,
        result->points, result->stats, result->vitals,
        FP2_DSS_SLEEP_POINT_RESULT_BYTES, FP2_DSS_SLEEP_STATS_RESULT_BYTES, FP2_RADAR_SLEEP_VITALS_SIZE,
    };
    _Static_assert(sizeof(words) == FP2_DSS_SLEEP_RESULT_BYTES, "Mode 9 result descriptor");
    for (unsigned word = 0; word < sizeof(words) / sizeof(*words); ++word) {
        for (unsigned byte = 0; byte < sizeof(*words); ++byte) {
            payload[sizeof(*words) * word + byte] = (uint8_t)(words[word] >> (8 * byte));
        }
    }
}

bool fp2_mss_sleep_decode_result(Fp2DssSleepResult *result, const uint8_t *payload, size_t size) {
    if (size < FP2_DSS_SLEEP_RESULT_BYTES ||
        read_le32(payload) != DPM_RESULT_MESSAGE || read_le32(payload + 4) != DPM_RESULT_TYPE ||
        read_le32(payload + 8) != DPM_DSS_INSTANCE || read_le32(payload + 12) != DPM_RESULT_BODY_BYTES ||
        read_le32(payload + 32) != FP2_DSS_SLEEP_POINT_RESULT_BYTES ||
        read_le32(payload + 36) != FP2_DSS_SLEEP_STATS_RESULT_BYTES ||
        read_le32(payload + 40) != FP2_RADAR_SLEEP_VITALS_SIZE) {
        return false;
    }

    *result = (Fp2DssSleepResult){
        .points = read_le32(payload + 20),
        .stats = read_le32(payload + 24),
        .vitals = read_le32(payload + 28),
    };
    return true;
}

bool fp2_dss_sleep_publish_result(Fp2RadarMailbox *mailbox, const Fp2DssSleepResult *result) {
    uint8_t payload[FP2_DSS_SLEEP_RESULT_BYTES];
    fp2_dss_sleep_encode_result(payload, result);
    return fp2_radar_mailbox_send(mailbox, FP2_DSS_SLEEP_RESULT_CHANNEL, payload, sizeof(payload));
}
