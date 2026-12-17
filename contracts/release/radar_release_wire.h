#ifndef FP2_RADAR_RELEASE_WIRE_H
#define FP2_RADAR_RELEASE_WIRE_H

#include "wire_constants.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
    FP2_RELEASE_ATTRIBUTE = 0xf250,
    FP2_RELEASE_WRITE = FP2_WIRE_WRITE,
    FP2_RELEASE_RESPONSE = FP2_WIRE_RESPONSE,
    FP2_RELEASE_STATUS = 1,
    FP2_RELEASE_CONFIRM = 2,
    FP2_RELEASE_PAYLOAD = 19,
    FP2_RELEASE_MAX_GENERATION = 2048,
    // Software version (attribute 0x0102) reported by all three applications as a WORD.
    FP2_RADAR_FIRMWARE_VERSION = 1002,
};

typedef struct {
    uint8_t command;
    uint32_t challenge;
    uint32_t generation;
    uint32_t frames;
} Fp2ReleaseMessage;

static inline bool fp2_release_attribute(const uint8_t *payload, size_t size) {
    return size >= 2 && payload[0] == (FP2_RELEASE_ATTRIBUTE >> 8) &&
           payload[1] == (uint8_t)FP2_RELEASE_ATTRIBUTE;
}

static inline uint32_t fp2_release_read_be(const uint8_t *data) {
    return (uint32_t)data[0] << 24 | (uint32_t)data[1] << 16 |
           (uint32_t)data[2] << 8 | data[3];
}

static inline void fp2_release_write_be(uint8_t *data, uint32_t value) {
    data[0] = (uint8_t)(value >> 24);
    data[1] = (uint8_t)(value >> 16);
    data[2] = (uint8_t)(value >> 8);
    data[3] = (uint8_t)value;
}

static inline bool fp2_release_decode(Fp2ReleaseMessage *message, const uint8_t *payload,
                                     size_t size) {
    if (size != FP2_RELEASE_PAYLOAD || !fp2_release_attribute(payload, size) ||
        payload[2] != 6 || payload[3] != 0 || payload[4] != FP2_RELEASE_PAYLOAD - 5 ||
        payload[5] != 1 || (payload[6] != FP2_RELEASE_STATUS && payload[6] != FP2_RELEASE_CONFIRM)) {
        return false;
    }
    message->command = payload[6];
    message->challenge = fp2_release_read_be(payload + 7);
    message->generation = fp2_release_read_be(payload + 11);
    message->frames = fp2_release_read_be(payload + 15);
    return message->challenge != 0 && message->generation <= FP2_RELEASE_MAX_GENERATION;
}

static inline void fp2_release_encode(uint8_t payload[FP2_RELEASE_PAYLOAD], Fp2ReleaseMessage message) {
    payload[0] = FP2_RELEASE_ATTRIBUTE >> 8;
    payload[1] = (uint8_t)FP2_RELEASE_ATTRIBUTE;
    payload[2] = 6;
    payload[3] = 0;
    payload[4] = FP2_RELEASE_PAYLOAD - 5;
    payload[5] = 1;
    payload[6] = message.command;
    fp2_release_write_be(payload + 7, message.challenge);
    fp2_release_write_be(payload + 11, message.generation);
    fp2_release_write_be(payload + 15, message.frames);
}

#endif
