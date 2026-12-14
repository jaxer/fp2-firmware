"""Whole-configuration read-back answered by radar release 1001 (`host_link.c`)."""

from pathlib import Path

from tests.support import C_FLAGS, firmware, run_c

HERE = Path(__file__).parent


def test_readback_response_carries_zones_scalars_masks_and_states(tmp_path):
    sources = firmware(
        "host_link",
        "radar",
        "mss_fall",
        "posture",
        "person_detection",
    )
    run_c(
        tmp_path,
        "readback",
        HERE / "host_readback.c",
        *sources,
        flags=[*C_FLAGS, "-fsanitize=address,undefined"],
    )
