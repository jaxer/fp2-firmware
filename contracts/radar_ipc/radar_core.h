#ifndef FP2_RADAR_CORE_H
#define FP2_RADAR_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    FP2_RADAR_MSS,
    FP2_RADAR_DSS,
    FP2_RADAR_MSS_TO_BSS,
} Fp2RadarCore;

// Only the platform adapter defines the transport state.
typedef struct Fp2RadarMailbox Fp2RadarMailbox;

#endif
