#ifndef FP2_MSS_SLEEP_COMPLETION_H
#define FP2_MSS_SLEEP_COMPLETION_H

#include "mss_sleep_frame.h"

#define FP2_MSS_SLEEP_VIM_RANGE_PENDING UINT32_C(0xfffffe2c)
#define FP2_MSS_SLEEP_VIM_RANGE_ENABLE UINT32_C(0xfffffe3c)
#define FP2_MSS_SLEEP_VIM_RANGE_DISABLE UINT32_C(0xfffffe4c)

// Consume the mode 9 HWA frame-done and EDMA output events. The MSS can keep
// CPU IRQ delivery masked. Call from privileged mode using INTREQ3 for
// vim_pending and EDMA instance 0 for cc. Discard its result before first arm
// to drain any stale completion. Pass the subsequent bits to the frame poller.
unsigned fp2_mss_sleep_poll_range_completion(volatile uint32_t *cc, volatile uint32_t *vim_pending);

#endif
