"""Host rehearsal of the sleep application: DSS workers, MSS and the wire encoder.

The firmware sources are compiled into one shared library (`rehearsal.c` wires
them together) and fed synthetic range-FFT output of one breathing chest. No
points, vitals or tracks are injected: what the tests observe is what the
application computed. It does not model DSP timing or RF hardware.
"""

import ctypes as C
import os
from pathlib import Path
import struct
import subprocess
import time

import numpy as np

from tools.build.fetch_radar_gtrack import DEFAULT_OUTPUT, DIGESTS, LIBRARY_PATH, verify
from tests.support import FW, ROOT

STATUS = (
    "frame",
    "vital_frame",
    "points",
    "range_bin",
    "heart",
    "breath",
    "heart_confidence",
    "breath_confidence",
    "activity",
    "qualifier",
    "ever_acquired",
    "acquired",
    "tracker_locked",
    "area_presence",
    "target_x",
    "target_y",
    "area_variation",
    "motion",
    "activity_held",
)
REPORT = C.CFUNCTYPE(None, C.c_uint, C.POINTER(C.c_uint8), C.c_size_t)
SOURCES = """dss_angle dss_cube dss_direction dss_doppler dss_range dss_points
 dss_steering dss_cfar mailbox mailbox_port radar_antenna dss_fall_angle sleep_dpm
 mss_sleep mss_sleep_features mss_sleep_classifier mss_sleep_cloud mss_sleep_gtrack
 mss_sleep_projection mss_sleep_tracking mss_sleep_area mss_sleep_scene
 mss_sleep_dpm_config mss_sleep_acquisition mss_sleep_dma mss_sleep_rf radar mss_fall posture
 person_detection dss_sleep_capon dss_sleep_cloud dss_sleep_filter
 dss_sleep_fine dss_sleep_history dss_sleep_peaks dss_sleep_phase dss_sleep_points
 dss_sleep_range dss_sleep_rate dss_sleep_signal dss_sleep_spectrum
 dss_sleep_vital_log dss_sleep_vitals dss_sleep_waveform""".split()


# TI GTRACK's sine/cosine table lookup converts a negative float to uint32_t
# when an angle difference leaves its -179..180 degree table (a track behind
# the sensor gets azimuth + pi). That conversion is undefined in C: the
# device's Arm FPU saturates it to index 0, x86-64 wraps it far outside the
# table and crashes. Host builds use the device's conversion; the firmware
# compiles TI's file unchanged.
GTRACK_TABLE_INDEX = "i = (uint32_t) (theta - x1);"
DEVICE_TABLE_INDEX = "i = (theta - x1) > 0.0f ? (uint32_t) (theta - x1) : 0u;"


def device_gtrack_source(name, upstream, output):
    source = upstream / LIBRARY_PATH / name
    if name != "src/gtrack_math.c":
        return source
    text = source.read_text()
    if text.count(GTRACK_TABLE_INDEX) != 1:
        raise RuntimeError("GTRACK table lookup changed; review the host conversion")
    patched = Path(output).with_name("gtrack_math_device.c")
    patched.write_text(text.replace(GTRACK_TABLE_INDEX, DEVICE_TABLE_INDEX))
    return patched


def build(
    output,
    upstream=DEFAULT_OUTPUT,
    *,
    uniform=False,
    table_seeds=False,
    ti_solve=False,
    pair=False,
    cardiac=False,
):
    fw = FW
    for name in DIGESTS:
        try:
            verify(name, (upstream / LIBRARY_PATH / name).read_bytes())
        except FileNotFoundError as exc:
            raise RuntimeError(
                "Pinned GTRACK missing; run python3 project.py toolchains acquire"
            ) from exc
    subprocess.run(
        [
            os.environ.get("CC", "cc"),
            "-std=c11",
            "-O2",
            "-ffp-contract=off",
            "-fPIC",
            "-shared",
            "-DGTRACK_3D",
            "-I" + str(upstream),
            *(["-DFP2_DSS_TABLE_SEEDS"] if table_seeds else []),
            *(["-DFP2_DSS_REPLAY_TI_SLEEP"] if ti_solve else []),
            *(["-DFP2_SLEEP_BENCH_PAIR"] if pair else []),
            *(["-DFP2_SLEEP_REHEARSAL_CARDIAC"] if cardiac else []),
            *(["-DFP2_SLEEP_REHEARSAL_UNIFORM"] if uniform else []),
            "-include",
            str(fw["mss_sleep_gtrack_ti.h"]),
            *fw.include_flags(),
            str(Path(__file__).parent / "rehearsal.c"),
            *(str(fw[name + ".c"]) for name in SOURCES),
            *(
                str(device_gtrack_source(name, upstream, output))
                for name in DIGESTS
                if name.endswith(".c")
            ),
            "-lm",
            "-o",
            str(output),
        ],
        cwd=ROOT,
        check=True,
    )
    lib = C.CDLL(str(output))
    lib.sleep_rehearsal_create.argtypes = [REPORT, C.c_void_p]
    lib.sleep_rehearsal_create.restype = C.c_void_p
    lib.sleep_rehearsal_step.argtypes = [C.c_void_p] * 3
    lib.sleep_rehearsal_destroy.argtypes = [C.c_void_p]
    lib.sleep_rehearsal_uniform_control.argtypes = [C.c_void_p] * 3
    lib.sleep_rehearsal_component.argtypes = [C.c_void_p, C.c_uint]
    lib.sleep_rehearsal_component.restype = C.c_void_p
    return lib


def decode(frame, data):
    """Keep the complete encoded frame as well as decoded sleep observations."""
    result = dict(
        frame=frame,
        seconds=round(frame * 0.07, 6),
        wire_hex=data.hex(),
        operation=data[4],
    )
    payload = data[8:-2]
    if len(payload) < 2:
        raise ValueError("short attribute")
    result["attribute"] = f"0x{int.from_bytes(payload[:2], 'big'):04x}"
    if data[4] == 5 and payload[:5] == bytes.fromhex("015906000c"):
        b = payload[5:]
        if len(b) != 12:
            raise ValueError("wrong vital record size")
        result["vitals"] = dict(
            range_bin=b[0],
            heart=b[3],
            heart_confidence=b[5],
            breath=b[6],
            breath_confidence=b[8],
            count=b[9],
            motion=b[10],
            stage=b[11],
        )
    elif data[4] == 5 and len(payload) == 4 and payload[2] == 0:
        result["value"] = payload[3]
    return result


def cube(
    time_s,
    parameters,
    rng,
    jitter,
    *,
    scenario="desk",
    frequency_scale=1.0,
    jitter_scale=1.0,
    heart_mm=0.3,
    breath_rate=15.0,
    heart_rate=70.0,
    base_range=1.2,
):
    """One chest reflector, 96-tap Blackman/FFT128 range response, raw BPM chirps.

    Peak complex amplitude3500, receiver noise SD3 per quadrature are explicit
    synthetic choices, not a measured link budget. No multipath/body extent model.
    Desk: 12cm/s entry for5s, quiet then 180..210s typing, quiet recovery.
    Still: already seated at boot. Empty: receiver noise only.
    """
    sigma = 0.001 if scenario == "desk" and 180 <= time_s < 210 else 0.00015
    jitter = 0.9 * jitter + np.sqrt(1 - 0.9**2) * sigma * jitter_scale * rng.normal()
    entry = max(0.0, 5 - time_s) * 0.12 if scenario == "desk" else 0.0
    times = time_s + np.arange(144) * 0.00004
    displacement = (
        0.005 * np.sin(2 * np.pi * (breath_rate / 60) * frequency_scale * times)
        + 0.001
        * heart_mm
        * np.sin(2 * np.pi * (heart_rate / 60) * frequency_scale * times)
        + jitter
    )
    distance = base_range + entry
    instantaneous = distance + displacement
    if scenario == "desk" and time_s < 5:
        instantaneous -= 0.12 * (times - time_s)
    wavelength = 299792458 / float(parameters[2])
    phase = np.exp(1j * 4 * np.pi * instantaneous / wavelength)
    n = np.arange(96)
    window = np.blackman(96)
    response = (
        np.exp(
            2j * np.pi * (distance / parameters[0] - np.arange(128)[:, None]) * n / 128
        )
        @ window
        / window.sum()
    )
    signal = (
        3500
        * (1.2 / base_range) ** 2
        * response[:, None, None]
        * phase[None, :, None]
        * np.ones((1, 1, 4))
    )
    signal[:, np.arange(144) % 3 == 0] *= 2  # equal boresight TX0+TX2
    signal[:, np.arange(144) % 3 == 2] = 0  # TX0-TX2
    if scenario == "empty":
        signal.fill(0)
    signal += rng.normal(0, 3, signal.shape) + 1j * rng.normal(0, 3, signal.shape)
    iq = (
        np.stack((signal.imag, signal.real), axis=-1)
        .round()
        .clip(-32768, 32767)
        .astype("<i2")
    )
    return iq, jitter


def summarize(rows, reports, *, heart_truth=70.0, breath_truth=15.0):
    a = np.array(rows)

    def first(column):
        hits = a[a[:, STATUS.index(column)] != 0]
        return round(float(hits[0, 0]) * 0.07, 3) if len(hits) else None

    result = dict(
        first_acquisition_seconds=first("ever_acquired"),
        first_qualified_seconds=first("qualifier"),
        vital_report_count=sum("vitals" in p for p in reports),
        windows={},
    )
    v = a[a[:, 1] != 0]
    locked = (
        (v[:, 6] == 100)
        & (v[:, 7] == 100)
        & (abs(v[:, 4] - heart_truth) <= 3)
        & (abs(v[:, 5] - breath_truth) <= 1)
    )
    result["first_three_fresh_in_tolerance_seconds"] = next(
        (
            round(float(v[i, 0]) * 0.07, 3)
            for i in range(2, len(v))
            if locked[i - 2 : i + 1].all()
        ),
        None,
    )
    rate_locked = (
        (v[:, 6] >= 50)
        & (v[:, 7] >= 50)
        & (abs(v[:, 4] - heart_truth) <= 3)
        & (abs(v[:, 5] - breath_truth) <= 1)
    )
    result["first_three_correct_rate_updates_seconds"] = next(
        (
            round(float(v[i, 0]) * 0.07, 3)
            for i in range(2, len(v))
            if rate_locked[i - 2 : i + 1].all()
        ),
        None,
    )
    quiet = v[:, 0] * 0.07 < 175
    good = rate_locked[quiet]
    quiet_v = v[quiet]
    result["sustained_three_correct_before_175s"] = next(
        (
            round(float(quiet_v[i, 0]) * 0.07, 3)
            for i in range(2, len(quiet_v))
            if good[i - 2 :].all()
        ),
        None,
    )
    for start, end in ((120, 175), (180, 210), (270, 325)):
        sample = v[(v[:, 0] * 0.07 >= start) & (v[:, 0] * 0.07 < end)]
        packets = [
            p["vitals"]
            for p in reports
            if "vitals" in p and start <= p["seconds"] < end
        ]
        if not len(sample):
            continue
        result["windows"][f"{start}..{end}s"] = dict(
            fresh_updates=len(sample),
            heart_median=float(np.median(sample[:, 4])),
            heart_min=float(sample[:, 4].min()),
            heart_max=float(sample[:, 4].max()),
            breath_median=float(np.median(sample[:, 5])),
            breath_min=float(sample[:, 5].min()),
            breath_max=float(sample[:, 5].max()),
            both_confidence100_fraction=float(
                np.mean((sample[:, 6] == 100) & (sample[:, 7] == 100))
            ),
            packet_count=len(packets),
            wire_heart=sorted(set(p["heart"] for p in packets)),
            wire_breath=sorted(set(p["breath"] for p in packets)),
            wire_stage=sorted(set(p["stage"] for p in packets)),
            wire_motion=sorted(set(p["motion"] for p in packets)),
        )
    return result


def run(
    lib,
    *,
    seconds=330.0,
    seed=684330,
    scenario="desk",
    frequency_scale=1.0,
    jitter_scale=1.0,
    heart_mm=0.3,
    breath_rate=15.0,
    heart_rate=70.0,
    base_range=1.2,
):
    reports = []

    @REPORT
    def emit(frame, data, size):
        reports.append(decode(frame, C.string_at(data, size)))

    parameters = np.zeros(3, np.float32)
    handle = lib.sleep_rehearsal_create(emit, parameters.ctypes.data)
    if not handle:
        raise RuntimeError("sleep initialization failed (including GTRACK arena)")
    if base_range >= 1.8:
        lib.sleep_rehearsal_bed_length.argtypes = [C.c_void_p, C.c_uint]
        lib.sleep_rehearsal_bed_length(handle, 300)
    rows = []
    started = time.monotonic()
    try:
        rng = np.random.default_rng(seed)
        jitter = 0.0
        for frame in range(int(seconds / 0.07)):
            iq, jitter = cube(
                frame * 0.07,
                parameters,
                rng,
                jitter,
                scenario=scenario,
                frequency_scale=frequency_scale,
                jitter_scale=jitter_scale,
                heart_mm=heart_mm,
                breath_rate=breath_rate,
                heart_rate=heart_rate,
                base_range=base_range,
            )
            status = np.zeros(len(STATUS), np.float32)
            lib.sleep_rehearsal_step(handle, iq.ctypes.data, status.ctypes.data)
            rows.append(status.tolist())
    finally:
        lib.sleep_rehearsal_destroy(handle)
    return dict(
        scenario=scenario,
        seed=seed,
        simulated_seconds=seconds,
        frequency_scale=frequency_scale,
        jitter_scale=jitter_scale,
        heart_mm=heart_mm,
        breath_rate=breath_rate,
        heart_rate=heart_rate,
        base_range=base_range,
        host_seconds=time.monotonic() - started,
        parameters=dict(
            zip(
                ("range_step", "velocity_step", "center_frequency"), parameters.tolist()
            )
        ),
        summary=summarize(
            rows,
            reports,
            heart_truth=heart_rate * frequency_scale if heart_mm else 0,
            breath_truth=breath_rate * frequency_scale,
        ),
        status_fields=STATUS,
        status=rows,
        reports=reports,
    )


def uniform_control(lib, seconds=330.0):
    """Estimator isolation: uniform70ms float IQ, activity0/qualifier2 forced.

    This bypasses history, range/cloud and MSS. Never present it as application
    lock evidence. It identifies whether bad rates originate before estimation.
    """

    @REPORT
    def no_report(*_):
        raise AssertionError("uniform estimator control must not emit reports")

    parameters = np.zeros(3, np.float32)
    handle = lib.sleep_rehearsal_create(no_report, parameters.ctypes.data)
    if not handle:
        raise RuntimeError("sleep initialization failed")
    rows = []
    try:
        for update in range(int(seconds / 1.12)):
            times = (np.arange(300) - 299) * 0.07 + update * 1.12
            displacement = 0.005 * np.sin(2 * np.pi * 0.25 * times) + 0.0003 * np.sin(
                2 * np.pi * 70 / 60 * times
            )
            phase = (
                4 * np.pi / (299792458 / float(parameters[2])) * (1.2 + displacement)
            )
            signal = 3500 * np.exp(1j * phase)[:, None, None] * np.ones((1, 5, 12))
            iq = np.stack((signal.imag, signal.real), axis=-1).astype("<f4")
            rates = np.zeros(4, np.float32)
            lib.sleep_rehearsal_uniform_control(
                handle, iq.ctypes.data, rates.ctypes.data
            )
            rows.append([update * 1.12, *rates.tolist()])
    finally:
        lib.sleep_rehearsal_destroy(handle)
    a = np.array(rows)
    return dict(
        scenario="uniform-estimator-control",
        bypasses="range, history clocks, cloud, MSS admission/reporting",
        fields=["seconds", "heart", "breath", "heart_confidence", "breath_confidence"],
        status=rows,
        summary={
            f"{start}..{end}s": np.median(
                a[(a[:, 0] >= start) & (a[:, 0] < end), 1:], axis=0
            ).tolist()
            for start, end in ((120, 175), (270, 325))
            if seconds > start
        },
    )


def history_clock_control(lib):
    """Tag each cube by its physical frame; run the actual two history clocks.

    No chest/RF model or hand-written expected history is involved. A positive
    tag is acquisition age/order; zero is a cleared/unwritten sample.
    """

    class Schedule(C.Structure):
        _fields_ = [("count", C.c_uint16), ("interval", C.c_uint16)]

    class History(C.Structure):
        _fields_ = [
            ("deposits", C.c_uint32),
            ("offset", C.c_uint16),
            ("interval", C.c_uint16),
        ]

    lib.fp2_dss_sleep_vital_due.argtypes = [C.c_void_p, C.c_bool, C.c_uint16]
    lib.fp2_dss_sleep_vital_due.restype = C.c_bool
    lib.fp2_dss_sleep_deposit_history.argtypes = [
        C.c_void_p,
        C.c_uint16,
        C.c_void_p,
        C.c_void_p,
        C.c_int16,
    ]
    lib.fp2_dss_sleep_deposit_history.restype = C.c_bool
    lib.fp2_mss_sleep_project_history.argtypes = [C.c_void_p] * 3
    lib.fp2_mss_sleep_project_history.restype = C.c_bool
    packed = np.zeros((301, 5, 12, 2), "<i2")
    projected = np.zeros((300, 5, 12, 2), "<f4")
    raw = np.zeros((128, 144, 4, 2), "<i2")
    schedule, history, projection = Schedule(), History(), C.c_uint32()
    rows = []
    for frame in range(1, 513):
        raw[:, :, :, 1] = frame
        copied = lib.fp2_mss_sleep_project_history(
            C.byref(projection), packed.ctypes.data, projected.ctypes.data
        )
        due = lib.fp2_dss_sleep_vital_due(C.byref(schedule), frame == 1, 15)
        if copied != due:
            raise AssertionError("MSS and DSS must select the same vital frame")
        if due:
            tags = projected[:, 0, 3, 1].astype(int).tolist()
            rows.append(
                dict(
                    frame=frame,
                    tags=tags,
                    zero_samples=tags.count(0),
                    backwards_steps=int(np.sum(np.diff(np.array(tags)) < 0)),
                )
            )
        elif not lib.fp2_dss_sleep_deposit_history(
            C.byref(history), 15, packed.ctypes.data, raw.ctypes.data, 19
        ):
            raise AssertionError("valid diagnostic range was rejected")
    return dict(
        scenario="tagged-history-control",
        projections=rows,
        summary=[
            {k: v for k, v in row.items() if k != "tags"}
            for row in rows
            if row["frame"] in (16, 32, 320, 336, 512)
        ],
    )


def quiet_replay(lib, path):
    """Replay only complete physical windows. Never synthesize a prefix."""
    from tools.bench.word_stream import word_hash
    from tests.radar.sleep.vitals_state import VitalsState

    data = path.read_bytes()
    if len(data) != 1728 * 252:
        raise ValueError("incomplete SVQ1 capture")
    words = np.frombuffer(data, "<u4").reshape(-1, 63)
    samples = words[:, :60].view("<i2").reshape(-1, 60, 2).astype("<f4")
    state = VitalsState()
    lib.fp2_dss_sleep_vitals_init.argtypes = [C.c_void_p]
    lib.fp2_dss_sleep_vitals_init.restype = C.c_bool
    if not lib.fp2_dss_sleep_vitals_init(C.byref(state)):
        raise ValueError("pulse estimator initialization failed")
    lib.fp2_dss_sleep_cardiac.argtypes = [
        C.c_void_p,
        C.c_void_p,
        C.c_uint,
        C.c_float,
        C.c_uint8,
        C.c_void_p,
    ]
    lib.fp2_dss_sleep_cardiac.restype = None
    record = C.create_string_buffer(652)
    first = int(words[0, 60])
    steps = []
    last = None
    for i, row in enumerate(words):
        frame, control, checksum = map(int, row[60:])
        if frame != first + i or word_hash(row[:62].tolist()) != checksum:
            raise ValueError(f"bad SVQ1 row {i}")
        center = control & 255
        depth = (control >> 8) & 1023
        if center != last:
            state.heartbeat.bin_count = 0
            start = i
        last = center
        if frame % 16 or depth != 300 or i - start < 299:
            continue
        window = samples[i - 299 : i + 1]
        activity = (control >> 26) & 1
        stage = (control >> 18) & 255
        lib.fp2_dss_sleep_cardiac(
            C.byref(state), window.ctypes.data, depth, activity, stage, record
        )
        _, confidence, rate, _ = struct.unpack_from("<4f", record, 4)
        steps.append(
            dict(
                frame=frame,
                offset_seconds=(frame - first) * 0.07,
                center=center,
                activity=activity,
                stage=stage,
                heart=rate,
                confidence=confidence,
            )
        )
    return dict(
        evidence_class="recorded IQ, host cardiac replay",
        first_frame=first,
        windows=len(steps),
        reports=sum(r["confidence"] == 100 for r in steps),
        updates=steps,
    )
