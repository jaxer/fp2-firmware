#ifndef FP2_RADAR_MSS_CAPTURE_H
#define FP2_RADAR_MSS_CAPTURE_H

#include "host_link.h"
#include "mailbox_port.h"
#include "radar_capture.h"
#include "mss_flight.h"

enum {
    FP2_CAPTURE_CHECKPOINT_UNKNOWN = 0,
    FP2_CAPTURE_CHECKPOINT_BOOT = 1,
    FP2_CAPTURE_CHECKPOINT_FRAME_COMPLETE = 2,
    FP2_CAPTURE_CHECKPOINT_FLASH_COMPLETE = 3,
};

// Raw application-entry observation; the caller owns the read-only MMIO access.
void fp2_mss_capture_begin_frame(uint32_t clock_ms);
void fp2_mss_capture_measurement(void);
void fp2_mss_capture_boot(uint32_t reset_cause);
void fp2_mss_capture_observe(unsigned points, uint32_t clock_ms);
void fp2_mss_capture_events(uint32_t frame, uint32_t events);
void fp2_mss_capture_receive(const Fp2RadarCaptureRequest *request);
void fp2_mss_capture_set_generation(uint32_t generation);
void fp2_mss_capture_set_phase(const uint8_t *record, bool readable);
bool fp2_mss_capture_busy(void);
void fp2_mss_capture_poll(Fp2RadarMailbox *mailbox, Fp2RadarHostLink *host,
                          uint32_t now_ms, bool flash_busy);

#endif
