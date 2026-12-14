#ifndef FP2_RADAR_MSS_SLEEP_GTRACK_TI_H
#define FP2_RADAR_MSS_SLEEP_GTRACK_TI_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

void gtrack_assert(int condition);
float fp2_mss_sleep_gtrack_atanf(float value);

// GTRACK calls atanf; route it to our single-precision implementation.
#define atanf fp2_mss_sleep_gtrack_atanf

// The mode 9 caller leaves GTRACK's optional benchmark output null.
static inline uint32_t gtrack_getCycleCount(void) {
    return 0;
}

#endif
