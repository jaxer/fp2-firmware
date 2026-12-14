"""One case of the sleep vital chain after range selection, on the host-built firmware.

The target range is given: MSS gathering, history ring and projection feed the
DSP phase, FFT, rate and confidence stages. Range acquisition and tracking are
covered by `rehearsal.run`.
"""

import ctypes as C

import numpy as np

from tests.radar.sleep.rehearsal import REPORT


def run_case(
    lib,
    br,
    hr,
    distance,
    motion,
    seed,
    seconds=84,
    harmonic=0,
    cardiac=False,
    empty=False,
):
    @REPORT
    def no_report(*_):
        raise AssertionError("grid seam must not claim wire reports")

    p = np.zeros(3, np.float32)
    handle = lib.sleep_rehearsal_create(no_report, p.ctypes.data)
    if not handle:
        raise RuntimeError("initialization failed")
    center = round(distance / float(p[0]))
    frames = int(seconds / 0.07)
    times = np.arange(frames) * 0.07
    rng = np.random.default_rng(seed)
    jitter = np.zeros(frames)
    for i in range(1, frames):
        jitter[i] = 0.9 * jitter[i - 1] + np.sqrt(1 - 0.9**2) * motion * rng.normal()
    chirp_times = times[:, None] + np.arange(3)[None, :] * 0.00004
    displacement = 0.005 * np.sin(2 * np.pi * br / 60 * chirp_times) + jitter[:, None]
    if harmonic:
        displacement += 0.0003 * np.sin(2 * np.pi * br * harmonic / 60 * chirp_times)
    if hr:
        displacement += 0.0003 * np.sin(2 * np.pi * hr / 60 * chirp_times)
    phase = np.exp(
        1j * 4 * np.pi / (299792458 / float(p[2])) * (distance + displacement)
    )
    n = np.arange(96)
    window = np.blackman(96)
    response = (
        np.exp(
            2j
            * np.pi
            * (distance / float(p[0]) - np.arange(center - 2, center + 3)[:, None])
            * n
            / 128
        )
        @ window
        / window.sum()
    )
    signal = (
        3500
        * (1.2 / distance) ** 2
        * response[None, :, None, None]
        * phase[:, None, :, None]
        * np.ones((1, 1, 1, 4))
    )
    if empty:
        signal.fill(0)
    signal[:, :, 0] *= 2
    signal[:, :, 2] = 0
    noise = np.random.default_rng(seed + 100000)
    signal += noise.normal(0, 3, signal.shape) + 1j * noise.normal(0, 3, signal.shape)
    raw = (
        np.stack((signal.imag, signal.real), -1)
        .round()
        .clip(-32768, 32767)
        .astype("<i2")
    )
    if cardiac:
        values = np.zeros((frames // 16, 6), np.float32)
        lib.sleep_rehearsal_cardiac_grid.argtypes = [
            C.c_void_p,
            C.c_void_p,
            C.c_uint,
            C.c_uint,
            C.c_void_p,
        ]
        lib.sleep_rehearsal_cardiac_grid.restype = None
        try:
            lib.sleep_rehearsal_cardiac_grid(
                handle, raw.ctypes.data, center, frames, values.ctypes.data
            )
        finally:
            lib.sleep_rehearsal_destroy(handle)
        # As in the original grid, score from the fourth full projection.
        scored = values[300 // 16 + 3 :]
        result = dict(
            breath=br,
            heart=hr,
            range=distance,
            motion=motion,
            seed=seed,
            harmonic=harmonic,
            empty=empty,
            updates=len(scored),
        )
        for arm, index in [("cardiac", 0), ("compatible", 2)]:
            qualified = scored[:, index + 1] == 100
            errors = np.abs(scored[qualified, index] - hr)
            result[arm] = dict(
                reports=int(qualified.sum()),
                absolute_error=float(errors.sum()),
                max_error=float(errors.max()) if len(errors) else None,
            )
        return result
    rows = []
    try:
        for frame in range(frames):
            values = np.zeros(5, np.float32)
            if lib.sleep_rehearsal_uniform_stream(
                handle, raw[frame].ctypes.data, center, values.ctypes.data
            ):
                quality = int.from_bytes(
                    C.string_at(lib.sleep_rehearsal_component(handle, 4) + 152, 4),
                    "little",
                )
                rows.append([(frame + 1) * 0.07, *values.tolist(), quality])
    finally:
        lib.sleep_rehearsal_destroy(handle)
    a = np.array(rows)
    full = a[a[:, 5] == 300]
    # Exclude only the explicitly documented first three confidence-forming
    # estimates. All later abstentions count as rejections, not missing data.
    scored = full[3:]
    hr_valid = scored[:, 3] == 100
    br_valid = scored[:, 4] == 100
    hr_nonzero = scored[:, 1] > 0
    br_nonzero = scored[:, 2] > 0
    lock = (
        (full[:, 3] >= 50)
        & (full[:, 4] >= 50)
        & (abs(full[:, 1] - hr) <= 3)
        & (abs(full[:, 2] - br) <= 1)
    )
    first = (
        next(
            (
                round(float(full[i, 0]), 3)
                for i in range(2, len(full))
                if lock[i - 2 : i + 1].all()
            ),
            None,
        )
        if hr
        else None
    )
    result = dict(
        breath=br,
        heart=hr,
        respiratory_harmonic=harmonic,
        range=distance,
        motion_mm=motion * 1000,
        seed=seed,
        updates=len(scored),
        heart_conf100=int(hr_valid.sum()),
        breath_conf100=int(br_valid.sum()),
        heart_rejected=int((~hr_valid).sum()) if hr else 0,
        nonharmonic_rejections=int(
            np.sum((~hr_valid) & ((scored[:, 6].astype(int) & 4) == 0))
        )
        if hr
        else 0,
        missing_heart=int((~hr_nonzero).sum()) if hr else 0,
        false_heart_conf100=int(hr_valid.sum()) if not hr else 0,
        heart_max_error=float(np.max(abs(scored[hr_nonzero, 1] - hr)))
        if hr_nonzero.any() and hr
        else None,
        heart_conf100_max_error=float(np.max(abs(scored[hr_valid, 1] - hr)))
        if hr_valid.any() and hr
        else None,
        breath_max_error=float(np.max(abs(scored[br_nonzero, 2] - br)))
        if br_nonzero.any()
        else None,
        heart_median=float(np.median(scored[:, 1])),
        breath_median=float(np.median(scored[:, 2])),
        first_three_correct_seconds=first,
    )
    return result
