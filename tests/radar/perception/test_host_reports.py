"""Deferred host reports: ordering, queue overflow and sequence wrap (`host_link.c`)."""

from pathlib import Path

from tests.support import C_FLAGS, firmware, run_c

HERE = Path(__file__).parent


def test_report_order_overflow_and_sequence_wrap(tmp_path):
    sources = firmware(
        "host_link",
        "radar",
        "mss_fall",
        "posture",
        "person_detection",
    )
    run_c(
        tmp_path,
        "reports",
        HERE / "host_reports.c",
        *sources,
        flags=[*C_FLAGS, "-fsanitize=address,undefined"],
    )
