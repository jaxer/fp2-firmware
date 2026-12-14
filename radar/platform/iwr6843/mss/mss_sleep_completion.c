#include "mss_sleep_completion.h"

#include "mss_sleep_dma.h"

enum {
    EDMA_GLOBAL_INTERRUPT_ENABLE = 0x1050 / 4,
    EDMA_REGION_INTERRUPT_PENDING = 0x2068 / 4,
    EDMA_REGION_INTERRUPT_CLEAR = 0x2070 / 4,
    EDMA_COMPLETION_BIT = 1u << FP2_MSS_SLEEP_EDMA_OUTPUT_COMPLETION,
    HWA_DONE_VIM_BIT = 1u << (FP2_MSS_SLEEP_HWA_DONE_INTERRUPT % 32),
};

unsigned fp2_mss_sleep_poll_range_completion(volatile uint32_t *cc, volatile uint32_t *vim_pending) {
    unsigned complete = 0;
    if ((*vim_pending & HWA_DONE_VIM_BIT) != 0) {
        *vim_pending = HWA_DONE_VIM_BIT;
        complete |= FP2_MSS_SLEEP_RANGE_HWA_COMPLETE;
    }

    const uint32_t enabled = cc[EDMA_GLOBAL_INTERRUPT_ENABLE];
    if ((cc[EDMA_REGION_INTERRUPT_PENDING] & enabled & EDMA_COMPLETION_BIT) != 0) {
        cc[EDMA_REGION_INTERRUPT_CLEAR] = EDMA_COMPLETION_BIT;
        complete |= FP2_MSS_SLEEP_RANGE_EDMA_COMPLETE;
    }

    return complete;
}
