#ifndef FP2_RADAR_READBACK_WIRE_H
#define FP2_RADAR_READBACK_WIRE_H

#include "wire_constants.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// One-shot settings read-back answered by radar release 1001 and later: every
// zone, scalar, mask and the current zone occupancy in a single response. The
// factory applications do not answer it; the ESP32 reads their RAM instead.
// Request (QUERY):     F2 52 06 00 01 kind
// Response (RESPONSE): F2 52 06 len_hi len_lo kind status data...
// Values are the radar's stored values, the ones the factory RAM also holds:
// privacy expansion is stored as 3 - written value, close-away as
// "suppressed" (0 when enabled).
enum {
    FP2_READBACK_ATTRIBUTE = 0xf252,
    FP2_READBACK_FIRST_VERSION = 1001,
    FP2_READBACK_ALL = 1,
    FP2_READBACK_OK = 0,
    FP2_READBACK_UNSUPPORTED = 1,
    FP2_READBACK_REQUEST_SIZE = 6,
    FP2_READBACK_HEADER_SIZE = 7,
    FP2_READBACK_ZONES = 30,
    FP2_READBACK_MASK_BYTES = 40,
    // Per zone 1..30: active, sensitivity, type, close_away_suppressed, mask[40].
    FP2_READBACK_ZONE_BYTES = 4 + FP2_READBACK_MASK_BYTES,
    FP2_READBACK_ZONES_OFFSET = 0,
    // Per zone 1..30: 0 not configured, 1 vacant, 2 occupied.
    FP2_READBACK_STATES_OFFSET = FP2_READBACK_ZONES * FP2_READBACK_ZONE_BYTES,
    // Four big-endian words in FP2_READBACK_SCALAR_ATTRIBUTES order.
    FP2_READBACK_SCALARS_OFFSET = FP2_READBACK_STATES_OFFSET + FP2_READBACK_ZONES,
    FP2_READBACK_SCALAR_COUNT = 4,
    // Three masks in FP2_READBACK_MAP_ATTRIBUTES order.
    FP2_READBACK_MAPS_OFFSET = FP2_READBACK_SCALARS_OFFSET + 4 * FP2_READBACK_SCALAR_COUNT,
    FP2_READBACK_MAP_COUNT = 3,
    FP2_READBACK_DATA_SIZE = FP2_READBACK_MAPS_OFFSET + FP2_READBACK_MAP_COUNT * FP2_READBACK_MASK_BYTES,
    FP2_READBACK_RESPONSE_SIZE = FP2_READBACK_HEADER_SIZE + FP2_READBACK_DATA_SIZE,
};

// Privacy expansion, detection sensitivity, installation orientation, room placement.
#define FP2_READBACK_SCALAR_ATTRIBUTES {0x0106, 0x0111, 0x0122, 0x0170}
// Room, timeout and interference masks.
#define FP2_READBACK_MAP_ATTRIBUTES {0x0107, 0x0109, 0x0110}

static inline bool fp2_readback_attribute(const uint8_t *payload, size_t size) {
    return size >= 2 && payload[0] == (FP2_READBACK_ATTRIBUTE >> 8) &&
           payload[1] == (uint8_t)FP2_READBACK_ATTRIBUTE;
}

static inline void fp2_readback_request(uint8_t payload[FP2_READBACK_REQUEST_SIZE]) {
    payload[0] = FP2_READBACK_ATTRIBUTE >> 8;
    payload[1] = (uint8_t)FP2_READBACK_ATTRIBUTE;
    payload[2] = 6;
    payload[3] = 0;
    payload[4] = 1;
    payload[5] = FP2_READBACK_ALL;
}

static inline bool fp2_readback_is_request(const uint8_t *payload, size_t size) {
    return size == FP2_READBACK_REQUEST_SIZE && fp2_readback_attribute(payload, size) &&
           payload[2] == 6 && payload[3] == 0 && payload[4] == 1 &&
           payload[5] == FP2_READBACK_ALL;
}

// Fill the response header; returns the payload size for the status.
static inline size_t fp2_readback_response_header(uint8_t *payload, uint8_t kind, uint8_t status) {
    const size_t data = status == FP2_READBACK_OK ? FP2_READBACK_DATA_SIZE : 0;
    payload[0] = FP2_READBACK_ATTRIBUTE >> 8;
    payload[1] = (uint8_t)FP2_READBACK_ATTRIBUTE;
    payload[2] = 6;
    payload[3] = (uint8_t)((2 + data) >> 8);
    payload[4] = (uint8_t)(2 + data);
    payload[5] = kind;
    payload[6] = status;
    return FP2_READBACK_HEADER_SIZE + data;
}

// The data of a complete ALL response, or NULL. Any well-formed response sets
// *status; the data is returned only for FP2_READBACK_OK.
static inline const uint8_t *fp2_readback_match(const uint8_t *payload, size_t size, uint8_t *status) {
    if (size < FP2_READBACK_HEADER_SIZE || !fp2_readback_attribute(payload, size) ||
        payload[2] != 6 || (((size_t)payload[3] << 8) | payload[4]) != size - 5 ||
        payload[5] != FP2_READBACK_ALL) {
        return NULL;
    }
    *status = payload[6];
    if (*status != FP2_READBACK_OK || size != FP2_READBACK_RESPONSE_SIZE) {
        return NULL;
    }
    return payload + FP2_READBACK_HEADER_SIZE;
}

#endif
