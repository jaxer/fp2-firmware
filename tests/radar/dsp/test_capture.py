"""Radar capture in the DSS: buffer ownership, triggers and frame purity.

Capture is a bench-only build option (FP2_RADAR_CAPTURE). `capture.c` checks who
owns the capture buffers in each trigger mode; `capture_frame.c` checks that a
frame processed with capture compiled in equals the same frame without it.
"""

from pathlib import Path
import subprocess

import pytest

from tests.support import CC, C_FLAGS, FW, firmware, run_c

HERE = Path(__file__).parent
CAPTURE = ["-DFP2_RADAR_CAPTURE", "-DFP2_RADAR_CAPTURE_RAW=1"]
OWNERSHIP_SOURCES = [
    HERE / "capture.c",
    *firmware("dss_capture", "mailbox", "radar_antenna"),
]
FRAME_KERNELS = firmware(
    "dss_frame",
    "dss_capture",
    "dss_angle",
    "dss_cfar",
    "dss_cube",
    "dss_direction",
    "dss_doppler",
    "dss_points",
    "dss_steering",
    "mailbox",
    "radar_antenna",
)
TRIGGERS = {
    "idle-frame": [
        "-DFP2_RADAR_CAPTURE_IDLE_FRAME=3",
        "-DFP2_RADAR_CAPTURE_DYNAMIC_MIN=0",
    ],
    "event": ["-DFP2_RADAR_CAPTURE_IDLE_FRAME=0", "-DFP2_CAPTURE_TEST_EVENT"],
    "activity": [
        "-DFP2_RADAR_CAPTURE_IDLE_FRAME=0",
        "-DFP2_RADAR_CAPTURE_DYNAMIC_MIN=2",
        "-DFP2_RADAR_CAPTURE_QUIET_FRAMES=2",
        "-DFP2_RADAR_CAPTURE_SPACING_SECONDS=1",
        "-DFP2_CAPTURE_TEST_ACTIVITY",
    ],
    "session": ["-DFP2_CAPTURE_TEST_SESSION"],
}


@pytest.mark.parametrize("trigger", TRIGGERS)
def test_buffer_ownership(trigger, tmp_path):
    run_c(tmp_path, "capture", *CAPTURE, *TRIGGERS[trigger], *OWNERSHIP_SOURCES)


def syntax_check(*options):
    command = [
        CC,
        *C_FLAGS,
        *FW.include_flags(),
        *options,
        "-fsyntax-only",
        str(FW["dss_capture.c"]),
    ]
    return subprocess.run(command, capture_output=True, text=True)


def test_capture_source_refuses_a_product_build():
    result = syntax_check()
    assert result.returncode and "Bench capture must not be compiled" in result.stderr


@pytest.mark.parametrize(
    "option",
    [
        "-DFP2_DSS_STATIC_COHERENT_CHIRPS=1",
        "-DFP2_DSS_STATIC_ELEVATION_GROUPS=0",
        "-DFP2_DSS_STATIC_PROPOSAL_FILTER=0",
    ],
)
def test_capture_requires_the_complete_weak_static_preset(option):
    result = syntax_check(*CAPTURE, option)
    assert result.returncode and "complete weak-static preset" in result.stderr


@pytest.mark.parametrize("capon_lags", [0, 1])
@pytest.mark.parametrize("raw", [0, 1])
def test_capture_does_not_change_the_processed_frame(capon_lags, raw, tmp_path):
    product = tmp_path / "product.c"
    source = "#undef FP2_RADAR_CAPTURE\n" + FW["dss_frame.c"].read_text()
    product.write_text(
        source.replace("fp2_dss_process_frame", "product_fp2_dss_process_frame")
    )
    run_c(
        tmp_path,
        "frame",
        "-DFP2_RADAR_CAPTURE",
        f"-DFP2_RADAR_CAPTURE_RAW={raw}",
        "-DFP2_RADAR_CAPTURE_IDLE_FRAME=10",
        f"-DFP2_DSS_CAPON_LAGS={capon_lags}",
        HERE / "capture_frame.c",
        product,
        *FRAME_KERNELS,
    )
