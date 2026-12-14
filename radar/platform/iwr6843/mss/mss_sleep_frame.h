#ifndef FP2_MSS_SLEEP_FRAME_H
#define FP2_MSS_SLEEP_FRAME_H

#include "mailbox_port.h"
#include "mss_sleep_projection.h"

enum {
    FP2_MSS_SLEEP_DPM_CHANNEL = 6,
    FP2_MSS_SLEEP_RANGE_FRAME_BYTES = 44,
    FP2_MSS_SLEEP_RANGE_HWA_COMPLETE = 1u << 0,
    FP2_MSS_SLEEP_RANGE_EDMA_COMPLETE = 1u << 1,
};

typedef enum {
    FP2_MSS_SLEEP_RANGE_ACQUIRING,
    FP2_MSS_SLEEP_RANGE_SEND_PENDING,
    FP2_MSS_SLEEP_RANGE_MAILBOX_PENDING,
} Fp2MssSleepRangePhase;

typedef struct {
    Fp2MssSleepHistoryProjection projection;
    Fp2MssSleepRangePhase phase;
    unsigned completion;
    Fp2MssSleepUniformHistory uniform;
    unsigned fine_history_frame;
    unsigned fine_history_range;
} Fp2MssSleepRangeFrame;

typedef struct {
    Fp2RadarMailbox *mailbox;
    volatile uint32_t *hwa;
    volatile uint32_t *vim_done_enable;
    volatile uint32_t *vim_done_disable;
    Fp2DssIq16 *packed_history;
    Fp2DssComplexImRe *shared_history;
    uint32_t mss_cube_address;
    uint32_t mss_cube_bytes;
    volatile Fp2RadarSleepRuntime *runtime;
    volatile uint32_t *edma; // Optional in isolated frame protocol fixtures.
    bool copy_fine_history; // Copy the fine-motion slice of each completed raw cube.
} Fp2MssSleepRangePort;

#ifdef FP2_SLEEP_BENCH_PAIR
void fp2_sleep_tracker_sample(const volatile uint32_t *cube, float distance);
void fp2_sleep_quiet_sample(const Fp2DssIq16 *sample, const volatile Fp2RadarSleepRuntime *runtime);
#endif
#ifdef FP2_SLEEP_BENCH_VITALS
void fp2_sleep_vital_input(const volatile uint32_t *cube, const volatile Fp2RadarSleepRuntime *runtime);
#endif

// Encode the mode 9 DPM result. The first buffer is the range cube. Its
// address is the MSS alias and the unused DPM buffer slots are zero. This
// helper describes the single-bank cube used with fine motion disabled.
// FP2_RADAR_BENCH alone uses two reserved words for completed-frame IQ taps;
// that build requires mss_cube_address to name the readable physical MSS alias.
void fp2_mss_sleep_encode_range_frame(uint8_t payload[FP2_MSS_SLEEP_RANGE_FRAME_BYTES],
                                      uint32_t mss_cube_address);

// Start with a zeroed frame and armed acquisition. Supply newly observed HWA
// and EDMA completion bits from their interrupt handlers. Return true when
// the DSP mailbox has accepted the current descriptor and HWA is armed again.
// Supply the configured cube size, or zero to use the single-bank size.
// Call from the task that owns the mailbox.
bool fp2_mss_sleep_poll_range_frame(Fp2MssSleepRangeFrame *frame, const Fp2MssSleepRangePort *port,
                                    unsigned completed);

#endif
