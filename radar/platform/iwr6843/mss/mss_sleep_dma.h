#ifndef FP2_MSS_SLEEP_DMA_H
#define FP2_MSS_SLEEP_DMA_H

#include "mss_sleep_acquisition.h"
#include <stdbool.h>

enum {
    FP2_MSS_SLEEP_EDMA_CC = 0x50010000,
    FP2_MSS_SLEEP_EDMA_ADC_BUFFER = 0x21000000,
    FP2_MSS_SLEEP_EDMA_HWA_MEMORY = 0x21030000,
    FP2_MSS_SLEEP_EDMA_RANGE_CUBE = 0x20000000,
    FP2_MSS_SLEEP_EDMA_OUTPUT_COMPLETION = 16,
    FP2_MSS_SLEEP_HWA_DONE_INTERRUPT = 126,
    FP2_MSS_SLEEP_DMA_STRIDE_ERROR = -6001,
};

// Keep these four words visible to EDMA throughout acquisition.
extern const uint32_t fp2_mss_sleep_dma_signatures[4];
extern uint32_t fp2_mss_sleep_dma_fine_trigger_words[2];

// Program the five fixed range channels in EDMA instance 0, shadow region 0.
// Supply the EDMA addresses of the range cube and four signature words.
void fp2_mss_sleep_configure_range_edma(volatile uint32_t *cc,
                                       uint32_t cube, uint32_t signatures);

// Unused alternative to fp2_mss_sleep_store_fine_range: chain the fine-motion
// copy in EDMA. The trigger words must remain accessible to EDMA.
void fp2_mss_sleep_configure_fine_range_edma(volatile uint32_t *cc, uint32_t cube,
                                            uint32_t signatures, uint32_t trigger_words);

// Fine-motion history. The cube is the completed, still-raw range bank
// followed by an equal-size (0x48000-byte) history bank. Store six physical
// chirps in slot frame%24 for every range, starting with frame 0; never call
// before both HWA and output-EDMA completion.
void fp2_mss_sleep_store_fine_history(volatile uint32_t *cube, unsigned frame);
// One96-byte range per main-loop visit, retaining UART/RF service between rows.
void fp2_mss_sleep_store_fine_range(volatile uint32_t *cube, unsigned frame, unsigned range);

// Validate/repair live and shadow ADC-input and cube-output strides before
// arming HWA. False means readback still disagrees and acquisition must not
// start. No active transfer may run during this check.
bool fp2_mss_sleep_prepare_output_edma(volatile uint32_t *cc);
extern uint32_t fp2_mss_sleep_stride_seen, fp2_mss_sleep_stride_repairs, fp2_mss_sleep_stride_faults;
#ifdef FP2_RADAR_BENCH
extern uint32_t fp2_mss_sleep_fine_history_copies;
#include "radar_bench.h"
extern uint32_t fp2_mss_sleep_path_words[44];
extern uint32_t fp2_mss_sleep_acquisition_words[FP2_SLEEP_STREAM_PATH_EXTRA_WORDS];
extern bool fp2_mss_sleep_path_requested, fp2_mss_sleep_path_ready;
void fp2_mss_sleep_latch_path(void);
#endif

// Enable the installed frame-done interrupt and prime the HWA ping/pong loop.
// Use VIM's mask-set word for IRQ 126. Use this again after each finished frame.
void fp2_mss_sleep_arm_range_hwa(volatile uint32_t *hwa, volatile uint32_t *vim_mask_set);

// Use VIM's mask-clear word for IRQ 126 after both HWA and EDMA completion.
void fp2_mss_sleep_disarm_range_hwa(volatile uint32_t *hwa, volatile uint32_t *vim_mask_clear);

#endif
