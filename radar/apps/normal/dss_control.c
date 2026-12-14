#include "dss_control.h"
#include "dss_adc.h"

enum {
    HEADER_BYTES = 8,
    CONTROL_CONFIG_BYTES = 204,
    FRAME_OFFSET = 20,
    PROFILE_BYTES = 44,
    CHIRP_BYTES = 20,
};

_Static_assert(FP2_DSS_CONTROL_BYTES == HEADER_BYTES + CONTROL_CONFIG_BYTES + PROFILE_BYTES +
               2 * sizeof(uint32_t) + CHIRP_BYTES * FP2_DSS_CHIRPS_PER_LOOP,
               "normal RF configuration packet length");

static uint16_t get16(const uint8_t *data) {
    return (uint16_t)((uint16_t)data[1] << 8 | data[0]);
}

static uint32_t get32(const uint8_t *data) {
    return (uint32_t)get16(data + 2) << 16 | get16(data);
}

static bool normal_config(const uint8_t *config, uint32_t size) {
    if (size != FP2_DSS_CONTROL_BYTES - HEADER_BYTES) {
        return false;
    }

    // The configuration union contains four MSS profile handles before rlFrameCfg.
    // Their addresses have no meaning on the DSS. They indicate which profiles follow.
    const uint8_t *frame = config + FRAME_OFFSET;
    if (get32(config) != UINT32_C(0xa0000000) || !get32(config + 4) ||
        get32(config + 8) || get32(config + 12) || get32(config + 16) ||
        get16(frame + 2) != 0 || get16(frame + 4) != FP2_DSS_CHIRPS_PER_LOOP - 1 ||
        get16(frame + 6) != FP2_DSS_ADC_LOOPS || get16(frame + 8) != 0 ||
        get32(frame + 12) != 20000000) {
        return false;
    }

    const uint8_t *profile = config + CONTROL_CONFIG_BYTES;
    if (get16(profile) != 0 || get32(profile + 4) != UINT32_C(0x58e38e38) ||
        get32(profile + 8) != 1400 || get32(profile + 12) != 630 ||
        get32(profile + 16) != 6600 || get16(profile + 28) != 1414 ||
        get16(profile + 30) != 0 || get16(profile + 32) != FP2_DSS_ADC_SAMPLES ||
        get16(profile + 34) != 4364 || get32(profile + PROFILE_BYTES) != FP2_DSS_CHIRPS_PER_LOOP) {
        return false;
    }

    const uint8_t *chirp = profile + PROFILE_BYTES + sizeof(uint32_t);
    for (unsigned i = 0; i < FP2_DSS_CHIRPS_PER_LOOP; ++i, chirp += CHIRP_BYTES) {
        if (get16(chirp) != i || get16(chirp + 2) != i || get16(chirp + 4) != 0 ||
            get32(chirp + 8) != 0 || get32(chirp + 12) != 0 ||
            get16(chirp + 16) != 0 || get16(chirp + 18) != (1u << i)) {
            return false;
        }
    }
    return get32(chirp) == 0;  // BPM chirp count.
}

Fp2DssControl fp2_dss_decode_control(const uint8_t *message, size_t available) {
    if (available < HEADER_BYTES) {
        return FP2_DSS_CONTROL_IGNORE;
    }
    const uint32_t size = get32(message + 4);
    if (size > available - HEADER_BYTES) {
        return FP2_DSS_CONTROL_IGNORE;
    }
    switch (get32(message)) {
    case UINT32_C(0xabcd1234):
        return normal_config(message + HEADER_BYTES, size) ? FP2_DSS_CONTROL_CONFIGURE :
               FP2_DSS_CONTROL_UNSUPPORTED;
    case UINT32_C(0xabcd1235):
        return size == 40 ? FP2_DSS_CONTROL_OPEN : FP2_DSS_CONTROL_IGNORE;
    case UINT32_C(0xabcd1236):
        return size == 0 ? FP2_DSS_CONTROL_CLOSE : FP2_DSS_CONTROL_IGNORE;
    case UINT32_C(0xabcd1237):
        return size == 8 && get32(message + HEADER_BYTES) == UINT32_C(0xa0000000) ?
               FP2_DSS_CONTROL_START : FP2_DSS_CONTROL_IGNORE;
    case UINT32_C(0xabcd1238):
        return size == 0 ? FP2_DSS_CONTROL_STOP : FP2_DSS_CONTROL_IGNORE;
    default:
        return FP2_DSS_CONTROL_IGNORE;
    }
}
