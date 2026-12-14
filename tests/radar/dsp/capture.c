#include "mailbox_port.h"
#include "radar_antenna.h"
#include "dss_capture.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static Fp2RadarCaptureRequest sent;
static bool allow_send;
bool fp2_radar_mailbox_send(Fp2RadarMailbox *mailbox, uint8_t channel,
                            const uint8_t *bytes, size_t count) {
    (void)mailbox;
    assert(channel == FP2_CAPTURE_CHANNEL && count == sizeof(sent));
    if (!allow_send) {
        return false;
    }
    memcpy(&sent, bytes, count);
    return true;
}

int main(void) {
    static Fp2DssFrameScratch scratch;
    static Fp2DssIq16 history[212 * 12 * 8];
    Fp2DssWorkspace workspace = {
        .scratch = &scratch,
        .cube = {.bins = (Fp2DssIq16 *)(uintptr_t)0x20000000},
        .history = {.planes = {history, history + 132 * 12 * 8}, .oldest = 5,
                    .layout = FP2_DSS_HISTORY_RANGE_BANKS, .split_range = 132},
    };
    for (size_t i = 0; i < sizeof(history); ++i) {
        ((uint8_t *)history)[i] = (uint8_t)(i * 13 + 19);
    }
    Fp2RadarAntennaConfig antenna = {.geometry = fp2_radar_normal_geometry};
    fp2_radar_load_phase_record(NULL, 0, &antenna.calibration);
    Fp2RadarMailbox mailbox = {0};
#ifdef FP2_CAPTURE_TEST_SESSION
    const unsigned last_frame = 1604;
#elif defined(FP2_CAPTURE_TEST_ACTIVITY)
    const unsigned last_frame = 23;
#else
    const unsigned last_frame = 3;
#endif
    for (unsigned frame = 1; frame <= last_frame; ++frame) {
        memset(scratch.heatmap, 0x11, sizeof(scratch.heatmap));
        memset(scratch.conditioned, 0x22, sizeof(scratch.conditioned));
        scratch.adc.ready = true;
        scratch.adc.in_frame = false;
        fp2_dss_capture_before(&workspace);
        memset(scratch.conditioned, 0x33, sizeof(scratch.conditioned));
        memset(scratch.points.slots[frame & 1], 0x44, sizeof(scratch.points.slots[0]));
        Fp2RadarFrameDescriptor descriptor = {0x7e1000 + (frame & 1) * 2600, 1, 2, frame};
#ifdef FP2_CAPTURE_TEST_EVENT
        // A birth decision now belongs to this held frame; asynchronous
        // previous-frame triggers cannot select a later empty cube.
        const bool expected = false;
        const unsigned reason = 0;
#elif defined(FP2_CAPTURE_TEST_SESSION)
        // Exact session defaults, 299-vs-300 quiet-frame boundary, and full ACK.
        descriptor.dynamic_count = frame == 301 || frame == 601 || frame == 902 ||
                                   frame == 1203 || frame == 1604 ? 3 : 2;
        const bool expected = frame == 100 || frame == 301 || frame == 902 || frame == 1203 || frame == 1604;
        const unsigned reason = frame == 100 ? FP2_CAPTURE_IDLE : FP2_CAPTURE_ACTIVITY;
#elif defined(FP2_CAPTURE_TEST_ACTIVITY)
        // Include sub-threshold (one-point) quiet, continuous activity (no
        // re-trigger). The MSS now applies the per-session spacing policy.
        descriptor.dynamic_count = frame < 3 || (frame >= 6 && frame <= 7) ||
                                   (frame >= 11 && frame <= 12) ? 1 : 3;
        const bool expected = frame == 3 || frame == 8 || frame == 13;
        const unsigned reason = FP2_CAPTURE_ACTIVITY;
#else
        const bool expected = frame == 3;
        const unsigned reason = FP2_CAPTURE_IDLE;
#endif
        fp2_dss_capture_after(&workspace, &antenna, FP2_DSS_CLUTTER_RETAIN_OUTPUT, &descriptor);
        assert(scratch.adc.ready && !scratch.adc.in_frame);
        assert(fp2_dss_capture_held());
        const Fp2RadarCaptureHeader *h = (const Fp2RadarCaptureHeader *)scratch.heatmap;
        assert(h->magic == FP2_CAPTURE_MAGIC && h->reason == (expected ? reason : 0) && h->oldest == 5 && h->mode == 0);
        assert((h->flags & 12) == (4u | (FP2_DSS_WEAK_STATIC ? 8u : 0u)));
        assert(!memcmp(h->geometry, &antenna.geometry, 24));
        assert(!memcmp(h->calibration, &antenna.calibration, 100));
        const uint8_t *data = (const uint8_t *)h + sizeof(*h);
        assert(!memcmp(data, history, sizeof(history)));
        data += sizeof(history);
        for (size_t i = 0; i < FP2_CAPTURE_CONDITIONED_BYTES; ++i) {
            assert(data[i] == 0x22);
        }
        data += FP2_CAPTURE_CONDITIONED_BYTES;
        assert(!memcmp(data, scratch.points.slots[frame & 1], FP2_CAPTURE_POINTS_BYTES));
        allow_send = false;
        memset(&sent, 0, sizeof(sent));
        fp2_dss_capture_publish(&mailbox);
        assert(!sent.magic && fp2_dss_capture_held());
        allow_send = true;
        fp2_dss_capture_publish(&mailbox);
        assert(sent.magic == FP2_CAPTURE_MAGIC && sent.frame_number == frame);
        Fp2RadarCaptureAck ack = {FP2_CAPTURE_ACK, frame - 1, FP2_CAPTURE_MORE, 0};
        assert(!fp2_dss_capture_ack(&ack) && fp2_dss_capture_held());
        ack.frame_number = frame;
        ack.reserved = expected;
#ifdef FP2_CAPTURE_TEST_SESSION
        if (frame == 1203) {
            ack.status = FP2_CAPTURE_FULL;
        }
#endif
        assert(fp2_dss_capture_ack(&ack) && !fp2_dss_capture_held());
    }
    puts("Capture preserves pre-frame history/mode-zero input, result state and handshake ownership");
    return 0;
}
