#ifndef FP2_RADAR_RETIRE_WIRE_H
#define FP2_RADAR_RETIRE_WIRE_H

#include "wire_constants.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Return to the factory radar applications (release 1001 and later). The
// application erases the header sector of both release banks; on the next
// reset the loader finds no release and boots the factory application. The
// journal keeps its rows, so a later install continues with the next
// generation. Nothing else on the radar flash changes.
// Request (WRITE):     F2 53 06 00 04 'F' 'A' 'C' 'T'
// Response (RESPONSE): F2 53 06 00 05 'F' 'A' 'C' 'T' status (0 done, 1 refused)
enum {
    FP2_RETIRE_ATTRIBUTE = 0xf253,
    FP2_RETIRE_REQUEST_SIZE = 9,
    FP2_RETIRE_RESPONSE_SIZE = 10,
    FP2_RETIRE_DONE = 0,
    FP2_RETIRE_REFUSED = 1,
};

static inline void fp2_retire_request(uint8_t payload[FP2_RETIRE_REQUEST_SIZE]) {
    static const uint8_t request[FP2_RETIRE_REQUEST_SIZE] = {0xf2, 0x53, 6, 0, 4, 'F', 'A', 'C', 'T'};
    for (size_t i = 0; i < FP2_RETIRE_REQUEST_SIZE; ++i) payload[i] = request[i];
}

static inline bool fp2_retire_is_request(const uint8_t *payload, size_t size) {
    uint8_t expected[FP2_RETIRE_REQUEST_SIZE];
    fp2_retire_request(expected);
    if (size != FP2_RETIRE_REQUEST_SIZE) return false;
    for (size_t i = 0; i < size; ++i) {
        if (payload[i] != expected[i]) return false;
    }
    return true;
}

static inline void fp2_retire_response(uint8_t payload[FP2_RETIRE_RESPONSE_SIZE], uint8_t status) {
    fp2_retire_request(payload);
    payload[4] = 5;
    payload[9] = status;
}

// Status of a retire response, or -1 when the payload is not one.
static inline int fp2_retire_status(const uint8_t *payload, size_t size) {
    if (size != FP2_RETIRE_RESPONSE_SIZE || payload[4] != 5) return -1;
    uint8_t expected[FP2_RETIRE_REQUEST_SIZE];
    fp2_retire_request(expected);
    for (size_t i = 0; i < FP2_RETIRE_REQUEST_SIZE; ++i) {
        if (i != 4 && payload[i] != expected[i]) return -1;
    }
    return payload[9];
}

#endif
