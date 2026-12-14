#ifndef FP2_RADAR_INSTALL_WIRE_H
#define FP2_RADAR_INSTALL_WIRE_H

#include "radar_release_wire.h"

enum {
    FP2_INSTALL_ATTRIBUTE = 0xf251,
    FP2_INSTALL_BEGIN = 1,
    FP2_INSTALL_BLOCK = 2,
    FP2_INSTALL_SEAL = 3,
    FP2_INSTALL_ABORT = 4,
    FP2_INSTALL_RECOVERY_PROBE = 5,
    FP2_INSTALL_DATA_BYTES = 512,
    FP2_INSTALL_HEADER = 19,
    FP2_INSTALL_REPLY = FP2_INSTALL_HEADER + 1,
    FP2_INSTALL_MAX_PAYLOAD = FP2_INSTALL_HEADER + FP2_INSTALL_DATA_BYTES,
};

typedef struct {
    uint8_t command;
    uint32_t generation;
    uint32_t value;
    uint32_t ticket;
} Fp2InstallMessage;

static inline bool fp2_install_attribute(const uint8_t *payload, size_t size) {
    return size >= 2 && payload[0] == (FP2_INSTALL_ATTRIBUTE >> 8) &&
           payload[1] == (uint8_t)FP2_INSTALL_ATTRIBUTE;
}

static inline bool fp2_install_decode(Fp2InstallMessage *message, const uint8_t *payload,
                                     size_t size, bool reply) {
    if (size < FP2_INSTALL_HEADER || !fp2_install_attribute(payload, size) ||
        payload[2] != 6 || (size_t)((unsigned)payload[3] << 8 | payload[4]) != size - 5 ||
        payload[5] != 1 || payload[6] < FP2_INSTALL_BEGIN || payload[6] > FP2_INSTALL_RECOVERY_PROBE) {
        return false;
    }
    message->command = payload[6];
    message->generation = fp2_release_read_be(payload + 7);
    message->value = fp2_release_read_be(payload + 11);
    message->ticket = fp2_release_read_be(payload + 15);
    const size_t expected = reply ? FP2_INSTALL_REPLY :
        (message->command == FP2_INSTALL_BLOCK ? FP2_INSTALL_MAX_PAYLOAD : FP2_INSTALL_HEADER);
    const bool probe = message->command == FP2_INSTALL_RECOVERY_PROBE;
    return size == expected && message->ticket != 0 &&
           (probe ? (message->generation == 0 && message->value == 0) :
            (message->generation != 0 && message->generation <= FP2_RELEASE_MAX_GENERATION));
}

static inline void fp2_install_encode(uint8_t *payload, size_t size, Fp2InstallMessage message) {
    payload[0] = FP2_INSTALL_ATTRIBUTE >> 8;
    payload[1] = (uint8_t)FP2_INSTALL_ATTRIBUTE;
    payload[2] = 6;
    payload[3] = (uint8_t)((size - 5) >> 8);
    payload[4] = (uint8_t)(size - 5);
    payload[5] = 1;
    payload[6] = message.command;
    fp2_release_write_be(payload + 7, message.generation);
    fp2_release_write_be(payload + 11, message.value);
    fp2_release_write_be(payload + 15, message.ticket);
}

#endif
