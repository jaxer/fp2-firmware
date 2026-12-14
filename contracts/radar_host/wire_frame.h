#ifndef FP2_WIRE_FRAME_H
#define FP2_WIRE_FRAME_H

#include "wire_constants.h"
#include <stddef.h>
#include <stdint.h>
#include <string.h>

enum {
    FP2_WIRE_HEADER_SIZE = 8,
    FP2_WIRE_FRAME_OVERHEAD = 10,
    FP2_WIRE_MAX_PAYLOAD = 2048,
    FP2_WIRE_MAX_FRAME = FP2_WIRE_MAX_PAYLOAD + FP2_WIRE_FRAME_OVERHEAD,
};

static inline uint8_t fp2_wire_header_checksum(const uint8_t *header) {
    uint8_t sum = 0;
    for (size_t i = 0; i < FP2_WIRE_HEADER_SIZE - 1; ++i) {
        sum = (uint8_t)(sum + header[i]);
    }
    return (uint8_t)(0u - sum);
}

static inline uint16_t fp2_wire_crc16(const uint8_t *data, size_t length) {
    uint16_t crc = 0xffff;
    for (size_t i = 0; i < length; ++i) {
        crc ^= data[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (uint16_t)((crc >> 1) ^ ((crc & 1u) ? 0xa001u : 0u));
        }
    }
    return crc;
}

static inline size_t fp2_wire_encode(uint8_t *output, size_t capacity, uint8_t sequence,
                                     uint8_t operation, const uint8_t *payload, size_t length) {
    if (length > FP2_WIRE_MAX_PAYLOAD || capacity < length + FP2_WIRE_FRAME_OVERHEAD) {
        return 0;
    }
    output[0] = 0x55;
    output[1] = 0;
    output[2] = 1;
    output[3] = sequence;
    output[4] = operation;
    output[5] = (uint8_t)(length >> 8);
    output[6] = (uint8_t)length;
    output[7] = fp2_wire_header_checksum(output);
    if (length) {
        memcpy(output + FP2_WIRE_HEADER_SIZE, payload, length);
    }
    const size_t checksum_offset = FP2_WIRE_HEADER_SIZE + length;
    const uint16_t crc = fp2_wire_crc16(output, checksum_offset);
    output[checksum_offset] = (uint8_t)crc;
    output[checksum_offset + 1] = (uint8_t)(crc >> 8);
    return length + FP2_WIRE_FRAME_OVERHEAD;
}

static inline int fp2_wire_sync(const uint8_t *data) {
    return data[0] == 0x55 && data[1] == 0 && data[2] == 1;
}

// Examine a candidate beginning at a known sync word.
static inline int fp2_wire_candidate(const uint8_t *data, size_t length) {
    if (length < FP2_WIRE_HEADER_SIZE) {
        return 0;
    }
    const size_t payload = ((size_t)data[5] << 8) | data[6];
    if (payload > FP2_WIRE_MAX_PAYLOAD || data[7] != fp2_wire_header_checksum(data)) {
        return -1;
    }
    const size_t total = payload + FP2_WIRE_FRAME_OVERHEAD;
    if (length < total) {
        return 0;
    }
    const size_t checksum_offset = total - 2;
    const uint16_t expected =
        (uint16_t)(data[checksum_offset] | ((uint16_t)data[checksum_offset + 1] << 8));
    return fp2_wire_crc16(data, checksum_offset) == expected ? (int)total : -1;
}

typedef struct {
    size_t offset;
    size_t length;
    uint32_t rejected;
} Fp2WireScan;

// Bytes before offset can be discarded. A later complete CRC-valid frame can
// replace an incomplete candidate. Preserve this across both sides of the link.
static inline Fp2WireScan fp2_wire_scan(const uint8_t *data, size_t size) {
    Fp2WireScan scan = {0, 0, 0};
    while (size - scan.offset >= 3) {
        const uint8_t *start = data + scan.offset;
        if (!fp2_wire_sync(start)) {
            ++scan.offset;
            continue;
        }
        const size_t remaining = size - scan.offset;
        const int length = fp2_wire_candidate(start, remaining);
        if (length > 0) {
            scan.length = (size_t)length;
            return scan;
        }
        if (length < 0) {
            ++scan.offset;
            ++scan.rejected;
            continue;
        }
        for (size_t next = 1; next + FP2_WIRE_FRAME_OVERHEAD <= remaining; ++next) {
            if (fp2_wire_sync(start + next)) {
                const int found = fp2_wire_candidate(start + next, remaining - next);
                if (found > 0) {
                    scan.offset += next;
                    scan.length = (size_t)found;
                    ++scan.rejected;
                    return scan;
                }
            }
        }
        return scan;
    }
    return scan;
}

#endif
