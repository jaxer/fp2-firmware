#include "mss_sleep_frame.h"

#include "mss_sleep_dma.h"

static void encode_range_frame(uint8_t payload[FP2_MSS_SLEEP_RANGE_FRAME_BYTES],
                               uint32_t mss_cube_address, uint32_t cube_bytes) {
    uint32_t words[] = {
        7, 2, 0xfeedfeedu, 28, // DPM result, relay, instance ID, body bytes
        0,                   // No application acknowledgment requested
        mss_cube_address, 0, 0, cube_bytes, 0, 0,
    };
#ifdef FP2_RADAR_BENCH
    // Reserved DPM result words, latched after both HWA and output EDMA finish.
    // MSS alias 0x51000000 and DSP 0x20000000 address the same physical L3.
    const volatile uint32_t *const raw=(const volatile uint32_t *)(uintptr_t)mss_cube_address;
    words[6]=raw[0];
    words[7]=raw[(19u*2304u+16u)/4u];
#endif
    _Static_assert(sizeof(words) == FP2_MSS_SLEEP_RANGE_FRAME_BYTES, "Mode 9 DPM mailbox payload");
    for (unsigned word = 0; word < sizeof(words) / sizeof(*words); ++word) {
        for (unsigned byte = 0; byte < sizeof(*words); ++byte) {
            payload[sizeof(*words) * word + byte] = (uint8_t)(words[word] >> (8 * byte));
        }
    }
}

void fp2_mss_sleep_encode_range_frame(uint8_t payload[FP2_MSS_SLEEP_RANGE_FRAME_BYTES],
                                      uint32_t mss_cube_address) {
    encode_range_frame(payload, mss_cube_address, sizeof(Fp2MssSleepRangeCube));
}

bool fp2_mss_sleep_poll_range_frame(Fp2MssSleepRangeFrame *frame, const Fp2MssSleepRangePort *port,
                                    unsigned completed) {
    const unsigned both = FP2_MSS_SLEEP_RANGE_HWA_COMPLETE | FP2_MSS_SLEEP_RANGE_EDMA_COMPLETE;
    if (frame->phase == FP2_MSS_SLEEP_RANGE_ACQUIRING) {
        frame->completion |= completed & both;
        if (frame->completion != both) {
            return false;
        }
        fp2_mss_sleep_disarm_range_hwa(port->hwa, port->vim_done_disable);
        if (port->copy_fine_history) {
            // Return to the main loop after each96-byte row so even a busy
            // L3 bus cannot turn the new producer into a long UART blackout.
            fp2_mss_sleep_store_fine_range((volatile uint32_t *)(uintptr_t)port->mss_cube_address,
                                           frame->fine_history_frame,frame->fine_history_range);
            if (++frame->fine_history_range<FP2_MSS_SLEEP_RANGE_BINS) return false;
            frame->fine_history_range=0;
            if (++frame->fine_history_frame==FP2_MSS_SLEEP_CHIRPS_PER_FRAME/6) frame->fine_history_frame=0;
        }
#ifdef FP2_RADAR_BENCH
        fp2_mss_sleep_latch_path();
#endif
        if (port->runtime && (port->runtime->range_control[1]==FP2_SLEEP_UNIFORM_HISTORY
            || port->runtime->range_control[1]==FP2_SLEEP_CARDIAC_HISTORY
            )) {
#ifdef FP2_SLEEP_BENCH_VITALS
            fp2_sleep_vital_input((const volatile uint32_t *)(uintptr_t)port->mss_cube_address,port->runtime);
#endif
#ifdef FP2_SLEEP_BENCH_PAIR
            // Projection replaces cube zero on every sixteenth frame.
            fp2_sleep_tracker_sample((const volatile uint32_t *)(uintptr_t)port->mss_cube_address,
                                     port->runtime->range[0]);
#endif
            fp2_mss_sleep_uniform_history(&frame->projection,&frame->uniform,
                port->packed_history,port->shared_history,port->runtime);
#ifdef FP2_SLEEP_BENCH_PAIR
            unsigned last=frame->uniform.next ? frame->uniform.next-1 : 299;
            fp2_sleep_quiet_sample(port->packed_history+last*FP2_DSS_SLEEP_SIGNAL_CELLS,port->runtime);
#endif
        } else if (!port->runtime || port->runtime->range_control[1]==FP2_SLEEP_SPLIT_HISTORY) {
            fp2_mss_sleep_project_history(&frame->projection,port->packed_history,port->shared_history);
        }
        frame->phase = FP2_MSS_SLEEP_RANGE_SEND_PENDING;
    }

    if (frame->phase == FP2_MSS_SLEEP_RANGE_SEND_PENDING) {
        uint8_t payload[FP2_MSS_SLEEP_RANGE_FRAME_BYTES];
        const uint32_t cube_bytes = port->mss_cube_bytes ? port->mss_cube_bytes : sizeof(Fp2MssSleepRangeCube);
        encode_range_frame(payload, port->mss_cube_address, cube_bytes);
        if (!fp2_radar_mailbox_send(port->mailbox, FP2_MSS_SLEEP_DPM_CHANNEL, payload, sizeof(payload))) {
            return false;
        }
        frame->phase = FP2_MSS_SLEEP_RANGE_MAILBOX_PENDING;
    }

    if (!fp2_radar_mailbox_sent(port->mailbox)) {
        return false;
    }
    if (port->edma && !fp2_mss_sleep_prepare_output_edma(port->edma)) return false;
    fp2_mss_sleep_arm_range_hwa(port->hwa, port->vim_done_enable);
    frame->phase = FP2_MSS_SLEEP_RANGE_ACQUIRING;
    frame->completion = 0;
    return true;
}
