"""Fall point refinement: results equal the reference implementation within the cycle budget.

`points_reference.inc` is a straightforward implementation of the refinement;
`points_budget.c` compares the firmware kernel with it, with and without the
bench cycle counter that bounds the work done per frame.
"""

from pathlib import Path
import subprocess

import pytest

from tests.support import CC, C_FLAGS, FW, firmware, run_c

HERE = Path(__file__).parent
KERNELS = firmware(
    "dss_fall_points",
    "dss_fall_cfar",
    "dss_fall_doppler",
    "dss_fall_fft",
    "dss_fall_twiddle",
    "dss_fall_window",
    "dss_fall_presence",
    "dss_fall_angle",
    "dss_fall_input",
)


@pytest.fixture(scope="module")
def reference(tmp_path_factory):
    output = tmp_path_factory.mktemp("fall-reference") / "reference.o"
    renames = [
        "-Dfp2_dss_fall_points=reference_points",
        "-Dfp2_dss_fall_detect=reference_detect",
    ]
    command = [
        CC,
        *C_FLAGS,
        *FW.include_flags(),
        *renames,
        "-x",
        "c",
        "-c",
        str(HERE / "points_reference.inc"),
    ]
    subprocess.run([*command, "-o", str(output)], check=True)
    return output


def test_refinement_matches_reference(reference, tmp_path):
    run_c(tmp_path, "budget", HERE / "points_budget.c", reference, *KERNELS)


def test_refinement_matches_reference_under_the_cycle_budget(reference, tmp_path):
    flags = [
        "-DFP2_RADAR_BENCH",
        "-DFP2_RADAR_BENCH_TEST_CLOCK",
        "-DFP2_RADAR_FALL_APP",
    ]
    run_c(
        tmp_path,
        "budget",
        *flags,
        HERE / "points_budget.c",
        HERE / "timing_clock.c",
        reference,
        *KERNELS,
    )
