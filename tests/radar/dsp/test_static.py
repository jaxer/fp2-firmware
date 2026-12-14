"""Static-view arithmetic, scratch lifetime and bounded proposals of the DSS frame."""

from pathlib import Path


from tests.support import firmware, run_c

HERE = Path(__file__).parent
KERNELS = firmware(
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


def test_in_place_average_and_workspace_contract(tmp_path):
    output = run_c(tmp_path, "static", HERE / "static.c", *KERNELS)
    assert "10000 cases, zero mismatches" in output


def test_bounded_proposal_decisions(tmp_path):
    run_c(tmp_path, "proposals", HERE / "proposals.c", *KERNELS)
