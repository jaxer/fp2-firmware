#ifndef FP2_WIRE_CONSTANTS_H
#define FP2_WIRE_CONSTANTS_H

// Keep this header declaration-only: codec include order affects loader layout.
enum {
    FP2_WIRE_QUERY = 1,
    FP2_WIRE_WRITE = 2,
    FP2_WIRE_ACK = 3,
    FP2_WIRE_RESPONSE = 4,
    FP2_WIRE_REPORT = 5,
};
#endif
