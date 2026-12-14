#include "mailbox_port.h"
#include "radar_antenna.h"
#include "dss_capture.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

bool product_fp2_dss_process_frame(Fp2DssWorkspace *, const Fp2RadarAntennaConfig *,
                                   Fp2DssClutterMode, uint32_t, uint32_t, Fp2RadarFrameDescriptor *);
bool fp2_radar_mailbox_send(Fp2RadarMailbox *mailbox, uint8_t channel, const uint8_t *bytes, size_t count) {
    (void)mailbox; (void)channel; (void)bytes; (void)count;
    return false;
}

static uint32_t random_state = 6843;
static uint32_t next_word(void) {
    random_state = random_state * UINT32_C(1664525) + UINT32_C(1013904223);
    return random_state;
}

int main(void) {
    static Fp2DssFrameScratch scratch[2];
    static Fp2DssIq16 cube[212 * 72 * 12], history[2][212 * 12 * 8];
    Fp2RadarAntennaConfig antenna = {.geometry = fp2_radar_normal_geometry};
    fp2_radar_load_phase_record(NULL, 0, &antenna.calibration);
    for (unsigned test = 0; test < 2000; ++test) {
        for (size_t i = 0; i < sizeof(cube) / sizeof(*cube); ++i) {
            uint32_t word = next_word();
            if (test % 7 == 0) word = 0;
            if (test % 7 == 1) word &= UINT32_C(0x003f003f);
            if (test % 7 == 2) word = (word & 1) ? UINT32_C(0x7fff8000) : UINT32_C(0x80007fff);
            memcpy(cube + i, &word, 4);
        }
        for (size_t i = 0; i < sizeof(history[0]) / sizeof(history[0][0]); ++i) {
            uint32_t word = next_word();
            memcpy(&history[0][i], &word, 4);
        }
        memcpy(history[1], history[0], sizeof(history[0]));
        for (size_t i = 0; i < sizeof(scratch[0].conditioned) / sizeof(Fp2DssIq16); ++i) {
            const uint32_t word = next_word();
            memcpy(scratch[0].conditioned + i, &word, 4);
        }
        memcpy(scratch[1].conditioned, scratch[0].conditioned, sizeof(scratch[0].conditioned));
        Fp2DssWorkspace workspace[2];
        for (unsigned i = 0; i < 2; ++i) {
            workspace[i] = (Fp2DssWorkspace){
                .cube = {cube, 212 * 72 * 12, 212, 72, 12, FP2_DSS_CUBE_RANGE_MAJOR},
                .history = {.planes = {history[i], history[i] + 132 * 12 * 8},
                            .plane_samples = 212 * 12, .oldest = test % 8,
                            .layout = FP2_DSS_HISTORY_RANGE_BANKS, .split_range = 132},
                .scratch = &scratch[i],
            };
        }
        const Fp2DssClutterMode mode = (Fp2DssClutterMode)(test % 5);
        Fp2RadarFrameDescriptor before, after;
        assert(product_fp2_dss_process_frame(workspace, &antenna, mode, 10, 0x7e1000, &before));
        fp2_dss_capture_before(workspace + 1);
        assert(fp2_dss_process_frame(workspace + 1, &antenna, mode, 10, 0x7e1000, &after));
        assert(fp2_dss_capture_held());
        const Fp2RadarCaptureHeader *header = (const Fp2RadarCaptureHeader *)scratch[1].heatmap;
        assert(header->flags == (FP2_RADAR_CAPTURE_RAW ? (32u | (FP2_DSS_CAPON_LAGS ? 2u : 0u) |
                                4u |
                                (FP2_DSS_WEAK_STATIC ? 8u : 0u)) : 0u));
        assert(!memcmp(&before, &after, sizeof(before)));
        assert(!memcmp(scratch[0].points.slots[0], scratch[1].points.slots[0], FP2_CAPTURE_POINTS_BYTES));
        assert(!memcmp(history[0], history[1], sizeof(history[0])));
        assert(workspace[0].history.oldest == workspace[1].history.oldest);
        const Fp2RadarCaptureAck ack = {FP2_CAPTURE_ACK, 10, FP2_CAPTURE_MORE, 0};
        assert(fp2_dss_capture_ack(&ack));
    }
    puts("Capture/product: 2000 full-frame differential cases, five modes, zero message/point/history byte mismatches");
    return 0;
}
