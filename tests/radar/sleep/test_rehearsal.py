"""Sleep application end to end on the host: synthetic range data in, wire reports out.

The firmware is compiled with the pinned TI GTRACK sources, so these tests are
skipped until `python project.py toolchains acquire` has fetched them. Rates and
confidences asserted here are what the application computed from the simulated
chest motion; nothing is injected after the range FFT.
"""

import ctypes as C

import numpy as np
import pytest

from tests.radar.sleep.grid import run_case
from tests.radar.sleep.rehearsal import (
    REPORT,
    STATUS,
    build,
    decode,
    history_clock_control,
    run,
    uniform_control,
)
from tests.support import require_gtrack

HISTORY_BYTES = 144000  # 300 frames x 5 range bins x 12 channels of complex float


@pytest.fixture(scope="module")
def application(tmp_path_factory):
    require_gtrack()
    return build(tmp_path_factory.mktemp("sleep") / "sleep.so")


@pytest.fixture(scope="module")
def uniform(tmp_path_factory):
    """Build whose vital estimator reads a uniformly sampled 300-frame history."""
    require_gtrack()
    library = build(tmp_path_factory.mktemp("sleep-uniform") / "sleep.so", uniform=True)
    library.sleep_rehearsal_uniform_stream.argtypes = [
        C.c_void_p,
        C.c_void_p,
        C.c_uint,
        C.c_void_p,
    ]
    library.sleep_rehearsal_uniform_stream.restype = C.c_bool
    return library


def vital_packets(result):
    return [report["vitals"] for report in result["reports"] if "vitals" in report]


def test_breathing_chest_is_tracked_admitted_and_reported(application):
    result = run(application, seconds=75)
    rows = np.array(result["status"])
    # Every 16th frame is a vital frame.
    assert list(rows[rows[:, 1] != 0, 0]) == list(range(16, len(rows) + 1, 16))
    assert result["summary"]["first_qualified_seconds"]
    for column in ("points", "heart", "breath"):
        assert rows[:, STATUS.index(column)].max() > 0
    reports = [report for report in result["reports"] if "vitals" in report]
    assert len(reports) > 5
    # The first report carries the start-up rates 70/15 with zero confidence:
    # a plausible number alone is not a measurement.
    first = reports[0]["vitals"]
    assert (first["heart"], first["breath"], first["heart_confidence"]) == (70, 15, 0)
    assert any(report["vitals"]["heart_confidence"] == 100 for report in reports)
    assert all(len(bytes.fromhex(report["wire_hex"])) == 27 for report in reports)

    repeat = run(application, seconds=75)
    assert result["status"] == repeat["status"]
    assert result["reports"] == repeat["reports"]


def test_quiet_area_recalibrates_without_a_target(application):
    ignore_reports = REPORT(lambda *_: None)  # must outlive the handle
    parameters = (C.c_float * 3)()
    handle = application.sleep_rehearsal_create(ignore_reports, C.addressof(parameters))
    assert handle
    step = application.sleep_rehearsal_quiet_area_step
    step.argtypes = [C.c_void_p]
    step.restype = C.c_uint
    try:
        # 20 frames fill the window; 1800 stable updates later the limit drops.
        assert [step(handle) for _ in range(1822)] == [30] * 1819 + [15] * 3
    finally:
        application.sleep_rehearsal_destroy(handle)


def test_empty_room_produces_no_track_and_no_vitals(application):
    result = run(application, seconds=30, scenario="empty")
    assert result["summary"]["first_acquisition_seconds"] is None
    assert result["summary"]["first_qualified_seconds"] is None
    assert result["summary"]["vital_report_count"] == 0
    assert all(row[4] == 0 and row[5] == 0 for row in result["status"])


def test_report_decoder_reads_attribute_and_vital_fields():
    header = bytes.fromhex("5500010005000000")
    assert decode(10, header + bytes.fromhex("01710001") + b"\0\0")["value"] == 1
    payload = bytes.fromhex("015906000c") + bytes(
        (19, 0, 0, 77, 0, 100, 16, 0, 100, 0, 5, 2)
    )
    vitals = decode(10, header + payload + b"\0\0")["vitals"]
    assert (vitals["range_bin"], vitals["heart"], vitals["breath"]) == (19, 77, 16)


def test_compatible_history_is_not_uniformly_sampled(application):
    """The factory-compatible history deposits 16 samples per 15-sample shift.

    The uniform estimator exists because of this; the test pins the property so a
    change to the compatible history is noticed.
    """
    result = history_clock_control(application)
    assert result["projections"][0]["tags"][-15:] == list(range(1, 16))
    last = result["projections"][-1]
    assert (last["zero_samples"], last["backwards_steps"]) == (19, 19)


def test_estimator_alone_locks_both_rates(application):
    result = uniform_control(application, seconds=140)
    assert "MSS" in result["bypasses"]
    heart, breath, heart_confidence, breath_confidence = result["summary"]["120..175s"]
    assert abs(heart - 70) <= 2 and abs(breath - 15) <= 2
    assert (heart_confidence, breath_confidence) == (100, 100)


def test_uniform_history_holds_each_frame_once_in_order(uniform):
    @REPORT
    def unexpected_report(*_):
        raise AssertionError("the history stage emits no wire packets")

    parameters = np.zeros(3, np.float32)
    handle = uniform.sleep_rehearsal_create(unexpected_report, parameters.ctypes.data)
    raw = np.zeros((5, 3, 4, 2), "<i2")
    values = np.zeros(5, np.float32)
    try:
        for frame in range(1, 513):
            raw[:, 0, :, 1] = 2 * frame
            raw[:, 1, :, 1] = frame
            values[:] = 0
            due = uniform.sleep_rehearsal_uniform_stream(
                handle, raw.ctypes.data, 19, values.ctypes.data
            )
            if due and frame >= 304:
                history = C.string_at(
                    uniform.sleep_rehearsal_component(handle, 12), HISTORY_BYTES
                )
                tags = np.frombuffer(history, "<f4").reshape(300, 5, 12, 2)[:, 0, 3, 1]
                assert tags.tolist() == list(range(frame - 299, frame + 1))
                assert values[4] == 300
        # A new range refills from scratch: nothing measured at the old range
        # survives into the first report at the new one.
        for center in (20, 19):
            for _ in range(16):
                due = uniform.sleep_rehearsal_uniform_stream(
                    handle, raw.ctypes.data, center, values.ctypes.data
                )
            assert due
            assert values.tolist() == [0, 0, 0, 0, 16]
    finally:
        uniform.sleep_rehearsal_destroy(handle)


@pytest.mark.parametrize("rate", (5, 5.5, 8, 10))
def test_breathing_slower_than_the_window_resolves_gets_no_confidence(uniform, rate):
    row = run_case(uniform, rate, 0, 1.2, 0, 684330)
    if rate == 10:
        assert row["breath_conf100"] == row["updates"]
    else:
        assert row["breath_max_error"] is None  # no positive rate was reported
        assert row["breath_conf100"] == 0


def test_slow_periodic_motion_with_a_track_reports_no_confident_breath(uniform):
    result = run(uniform, seconds=100, breath_rate=5.5, heart_mm=0, base_range=0.8)
    assert result["summary"]["first_acquisition_seconds"] is not None
    packets = vital_packets(result)
    assert packets
    # A held rate byte may still be sent; confidence must stay zero.
    assert all(packet["breath_confidence"] == 0 for packet in packets)


@pytest.mark.parametrize(
    "breath, heart, distance, motion, harmonic",
    [
        (10, 50, 0.8, 0, 0),
        (24, 100, 2.0, 0.00015, 0),
        (15, 70, 1.2, 0.00015, 0),
        (15, 0, 1.2, 0.00015, 0),
        (20, 0, 1.2, 0.00015, 3),
    ],
)
def test_rate_accuracy_and_confidence(
    uniform, breath, heart, distance, motion, harmonic
):
    row = run_case(uniform, breath, heart, distance, motion, 684330, harmonic=harmonic)
    assert row["breath_max_error"] < 1
    if not heart:
        assert row["false_heart_conf100"] == 0
        return
    assert row["heart_max_error"] < 3
    assert row["missing_heart"] == 0
    if (breath, heart) == (10, 50):
        # A 50/min pulse coincides with the fifth breathing harmonic: the value
        # is kept but may not be reported with confidence.
        assert row["heart_conf100"] == 0
    else:
        assert row["heart_rejected"] == 0


def test_no_confident_heart_rate_without_a_heartbeat(uniform):
    with_heartbeat = run(uniform, seconds=75)
    assert (
        with_heartbeat["summary"]["first_three_fresh_in_tolerance_seconds"] is not None
    )
    breathing_only = run(uniform, seconds=75, heart_mm=0)
    assert breathing_only["summary"]["first_qualified_seconds"] is not None
    packets = vital_packets(breathing_only)
    assert packets
    assert not any(
        packet["heart"] > 0 and packet["heart_confidence"] == 100 for packet in packets
    )
