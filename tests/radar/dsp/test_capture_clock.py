"""Frame timing recorded in the capture header, including cycle-counter wraps.

The DSS cycle counter is replaced by a variable the test advances.
"""

import pytest

from tests.support import COMPONENT, FW, run_c

FIXTURE = r"""
#include "dss_capture.h"
#include <assert.h>
#include <string.h>
static uint32_t ticks;
uint32_t fp2_dss_capture_test_cycles(void) { return ticks; }
void fp2_radar_encode_frame(uint8_t message[FP2_RADAR_MAILBOX_BYTES], const Fp2RadarFrameDescriptor *frame) {
    (void)message; (void)frame;
}
bool fp2_radar_mailbox_send(Fp2RadarMailbox *mailbox, uint8_t channel,
                          const uint8_t *payload, size_t size) {
    (void)mailbox; (void)channel; (void)payload; (void)size; return true;
}
static Fp2DssFrameScratch scratch;
static Fp2DssWorkspace workspace;
static Fp2RadarAntennaConfig antenna;
static uint8_t plane[FP2_CAPTURE_HISTORY_BYTES];
static void header(uint32_t maximum, uint32_t age) {
    Fp2RadarFrameDescriptor frame = {.frame_number = 37, .dynamic_count = 2, .static_count = 3};
    fp2_dss_capture_after(&workspace, &antenna, 0, &frame);
    const Fp2RadarCaptureHeader *h = (const void *)scratch.heatmap;
    assert(h->magic == FP2_CAPTURE_MAGIC && h->frame_number == 37);
#if FP2_RADAR_CAPTURE_RAW
    assert(h->dynamic_count == 2 && h->static_count == 3);
    assert(h->record_bytes == FP2_CAPTURE_RECORD_BYTES);
    assert(h->cube_bytes == FP2_CAPTURE_CUBE_BYTES && (h->flags & FP2_CAPTURE_BLOCKING_RAW));
#else
    assert(h->record_bytes == sizeof(*h));
    assert(h->cube_bytes == 0 && h->history_bytes == 0 && h->conditioned_bytes == 0 && h->points_bytes == 0);
    assert(!(h->flags & FP2_CAPTURE_BLOCKING_RAW));
#endif
    uint32_t timing[4]; memcpy(timing, h->reserved + 40, sizeof(timing));
#ifdef FP2_DSS_CAPTURE_TEST_CLOCK
    assert(timing[0] == FP2_CAPTURE_TIMING_MAGIC && timing[1] == maximum && timing[2] == age && timing[3] == 0);
#else
    (void)maximum; (void)age;
    assert(timing[0] == 0 && timing[1] == 0 && timing[2] == 0 && timing[3] == 0);
#endif
}
int main(void) {
    workspace.scratch = &scratch;
    workspace.history.layout = FP2_DSS_HISTORY_RANGE_BANKS;
    workspace.history.planes[0] = (void *)plane;
    workspace.history.planes[1] = (void *)plane;
    fp2_dss_capture_clock_start();
    fp2_dss_capture_frame_started();
    ticks += 600000u * 46; header(0, 46);
    ticks += 600000u * 54; fp2_dss_capture_frame_started(); header(100, 0);
    // More than four TSCL wraps, with every poll separated by < 2^32 cycles.
    for (unsigned i = 0; i < 5; ++i) { ticks += 3600000000u; fp2_dss_capture_clock_poll(); }
    fp2_dss_capture_frame_started(); header(30000, 0);
    ticks += 599999; fp2_dss_capture_clock_poll(); header(30000, 0);
    ++ticks; fp2_dss_capture_clock_poll(); header(30000, 1);
    // Reset retains neither the preceding gap nor fractional cycle remainder.
    fp2_dss_capture_clock_start(); fp2_dss_capture_frame_started(); header(0, 0);
    return 0;
}
"""


@pytest.mark.parametrize("clock, raw", [(True, False), (False, False), (True, True)])
def test_header_timing_with_and_without_a_clock(clock, raw, tmp_path):
    fixture = tmp_path / "clock.c"
    fixture.write_text(FIXTURE)
    flags = [
        "-DFP2_RADAR_CAPTURE",
        f"-DFP2_RADAR_CAPTURE_RAW={int(raw)}",
        "-I" + str(COMPONENT),
    ]
    if clock:
        flags.append("-DFP2_DSS_CAPTURE_TEST_CLOCK")
    run_c(tmp_path, "clock", *flags, fixture, FW["dss_capture.c"])
