#ifndef FP2_RADAR_SLEEP_RESULT_H
#define FP2_RADAR_SLEEP_RESULT_H

#include <stdint.h>

enum {
    FP2_DSS_SLEEP_RESULT_CHANNEL = 6,
    FP2_DSS_SLEEP_RESULT_BYTES = 44,
    FP2_DSS_SLEEP_POINT_RESULT_BYTES = 0x3ac4,
    FP2_DSS_SLEEP_STATS_RESULT_BYTES = 52,
    FP2_DSS_SLEEP_VITAL_RESULT_ADDRESS = 0x21084c40,
};

typedef struct {
    uint32_t points;
    uint32_t stats;
    uint32_t vitals;
} Fp2DssSleepResult;

#endif
