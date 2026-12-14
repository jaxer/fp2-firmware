#include "mss_soc.h"

#include <stdint.h>

#define TOP_RCM_BSS_CONTROL UINT32_C(0xffffe108)
#define TOP_RCM_SOFTSYSRST UINT32_C(0xffffe11c)
#define TOP_RCM_SPARE0 UINT32_C(0xffffe1ec)
#define TOP_RCM_SPARE1 UINT32_C(0xffffe1f0)
#define DSS_POWER_STATUS UINT32_C(0x500006c8)
#define DSS_POWER_CONTROL UINT32_C(0x500006cc)
#define DSS_STC_HALT_CONTROL UINT32_C(0x5000074c)
#define DSS_STC_STATUS UINT32_C(0x50040014)

enum {
    BSS_INITIAL_CLOCK_READY = 3u << 16,
    BSS_READY = 7u << 16,
    DSS_RESET_HALT = 1u << 17,
    DSS_EVENT_MASK = 1u << 18,
    DSS_FULL_POWER = 3u << 18,
    DSS_STC_RESET_HALT = 1u << 3,
    DSS_STC_RAN = 1,
    DSS_MAILBOX_READY = 1u << 17,
};

static volatile uint32_t *reg(uint32_t address) {
    return (volatile uint32_t *)(uintptr_t)address;
}

void fp2_mss_soc_release_bss(void) {
    volatile uint32_t *const control = reg(TOP_RCM_BSS_CONTROL);
    if ((*control & UINT32_C(0xffff0000)) == 0) {
        return;
    }
    // Clear the access keys and boot status while the BSS is halted.
    *control &= ~UINT32_C(0x0000ff00);
    *control &= ~UINT32_C(0x00ff0000);
    *control &= ~UINT32_C(0x000000ff);
    *reg(TOP_RCM_SPARE0) &= UINT32_C(0x0000ffff);
    if ((*control & UINT32_C(0xffff0000)) != 0) {
        *control &= UINT32_C(0x0000ffff);
    }
}

bool fp2_mss_soc_radio_clock_ready(void) {
    return (*reg(TOP_RCM_SPARE0) & BSS_INITIAL_CLOCK_READY) == BSS_INITIAL_CLOCK_READY;
}

bool fp2_mss_soc_radio_booted(void) {
    return (*reg(TOP_RCM_SPARE0) & BSS_READY) == BSS_READY;
}

bool fp2_mss_soc_release_dss(void) {
    volatile uint32_t *const control = reg(DSS_POWER_CONTROL);
    if ((*control & DSS_RESET_HALT) == 0) {
        return false;
    }
    if ((*reg(DSS_STC_STATUS) & DSS_STC_RAN) != 0) {
        *reg(DSS_STC_HALT_CONTROL) &= ~(uint32_t)DSS_STC_RESET_HALT;
    }
    *control &= ~(uint32_t)DSS_RESET_HALT;
    return true;
}

bool fp2_mss_soc_finish_dss_release(void) {
    if ((*reg(DSS_POWER_STATUS) & DSS_FULL_POWER) != DSS_FULL_POWER) {
        return false;
    }
    volatile uint32_t *const control = reg(DSS_POWER_CONTROL);
    if ((*control & DSS_EVENT_MASK) != 0) {
        *control &= ~(uint32_t)DSS_EVENT_MASK;
    }
    return true;
}

bool fp2_mss_soc_dss_ready(void) {
    return (*reg(TOP_RCM_SPARE1) & DSS_MAILBOX_READY) != 0;
}

void fp2_mss_soc_warm_reset(void) {
    *reg(TOP_RCM_SOFTSYSRST) = 0xad;
    __asm__ volatile ("dsb sy" ::: "memory");
}
