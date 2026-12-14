"""Frame tracker (`radar.c`) contracts on host C."""

from pathlib import Path

from tests.support import firmware, run_c

HERE = Path(__file__).parent
TRACKER = firmware("radar", "posture", "person_detection")


def test_frame_tracker_contracts(tmp_path):
    run_c(tmp_path, "frame_tracker", HERE / "frame_tracker.c", *TRACKER)
