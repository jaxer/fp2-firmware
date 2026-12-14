"""Platform ports that can run without the SoC: UART queue, bench telemetry, capture events."""

from pathlib import Path
import subprocess

import pytest

from tests.support import CC, C_FLAGS, ROOT, firmware, run_c

HERE = Path(__file__).parent
BENCH = [
    "-DFP2_RADAR_BENCH",
    "-DFP2_RADAR_BENCH_TEST_CLOCK",
    "-DFP2_RADAR_BENCH_DSS=0x800000",
]


def test_uart_transmit_queue_boundaries(tmp_path):
    flags = [*C_FLAGS, "-fsanitize=address,undefined"]
    run_c(tmp_path, "queue", HERE / "scia_queue.c", *firmware("mss_scia"), flags=flags)


@pytest.mark.parametrize("raw", [0, 1])
def test_capture_event_header_needs_no_application_headers(raw):
    command = [CC, *C_FLAGS, "-DFP2_RADAR_CAPTURE=1", f"-DFP2_RADAR_CAPTURE_RAW={raw}"]
    command += ["-Iradar/platform/iwr6843/common", "-fsyntax-only", "-x", "c", "-"]
    subprocess.run(
        command,
        input='#include "radar_capture_events.h"\n',
        text=True,
        cwd=ROOT,
        check=True,
    )


@pytest.mark.parametrize(
    "application, fixture",
    [
        ("NORMAL", "mss_snapshot"),
        ("FALL", "mode_timing"),
        ("FALL", "mss_snapshot"),
        ("SLEEP", "mode_timing"),
        ("SLEEP", "mss_snapshot"),
    ],
)
def test_bench_timing_words_and_uart_snapshot(application, fixture, tmp_path):
    flags = [] if application == "NORMAL" else [f"-DFP2_RADAR_{application}_APP"]
    run_c(tmp_path, fixture, *BENCH, *flags, HERE / (fixture + ".c"))
