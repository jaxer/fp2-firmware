#ifndef FP2_RADAR_MSS_CLOCK_H
#define FP2_RADAR_MSS_CLOCK_H

#include <stdint.h>

enum {
    RTIGCTRL = 0x00,
    RTITBCTRL = 0x04,
    RTIFRC0 = 0x10,
    RTIUC0 = 0x14,
    RTICPUC0 = 0x18,
    RTIA_TICKS_PER_MS = 200000,
};

static inline volatile uint32_t *fp2_radar_rti(unsigned offset) {
    return (volatile uint32_t *)(uintptr_t)(UINT32_C(0xfffffc00) + offset);
}

static inline void fp2_radar_start_clock(void) {
    *fp2_radar_rti(RTIGCTRL) = 0;
    *fp2_radar_rti(RTITBCTRL) = 0;
    *fp2_radar_rti(RTIFRC0) = 0;
    *fp2_radar_rti(RTIUC0) = 0;
    *fp2_radar_rti(RTICPUC0) = RTIA_TICKS_PER_MS - 1;
    *fp2_radar_rti(RTIGCTRL) = 1;
}

#endif
