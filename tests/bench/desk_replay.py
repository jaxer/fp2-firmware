"""Replay a recorded quiet-IQ stream through the host-built vital estimators.

Given the per-frame IQ the firmware streams in a paired bench session, compute
per-receiver spectra, votes and motion checks for every estimator update.
"""

import ctypes as C
import struct

import numpy as np

from tests.radar.sleep import rehearsal
from tests.radar.sleep.vitals_state import VitalsState

# Inverse of the BPM permutations in fp2_dss_sleep_gather_sample.
RX = np.tile([3, 1, 2, 0, 3, 1, 3, 1, 2, 0, 2, 0], 5)
BPM = 60 / (512 * 0.07)


def phase_fit(residual, bin_index):
    angle = np.arange(300) * (2 * np.pi * bin_index / 512)
    basis = np.column_stack([np.cos(angle), np.sin(angle)])
    a, b = [
        np.linalg.lstsq(basis[q], residual[q], rcond=None)[0]
        for q in (slice(150), slice(150, 300))
    ]
    amplitude = [float(np.linalg.norm(x)) for x in (a, b)]
    norm = amplitude[0] * amplitude[1]
    degrees = (
        float(np.degrees(np.arccos(np.clip(a @ b / norm, -1, 1)))) if norm else None
    )
    return dict(half_amplitudes=amplitude, phase_difference_degrees=degrees)


def receiver(lib, window, rx, stage):
    # The single-cell entry shares estimate_cell with the production vote.
    # Mask other receivers to inspect that receiver's FFT and UV01 flags.
    iq = window.copy()
    iq[:, RX != rx] = 0
    state = VitalsState()
    if not lib.fp2_dss_sleep_vitals_init(C.byref(state)):
        raise ValueError("vital workspace initialization failed")
    result = C.create_string_buffer(652)
    measure = lib.fp2_dss_sleep_measure_uniform_vitals
    measure.argtypes = [C.c_void_p, C.c_void_p, C.c_float, C.c_uint8, C.c_void_p]
    measure.restype = None
    # Activity is applied after the vote and does not change the FFT.
    measure(C.byref(state), iq.ctypes.data, 0, stage, result)
    tag, cell, abrupt, flags = struct.unpack_from("<4I", result, 140)
    if tag != 0x31305655:
        raise ValueError("missing UV01")
    phase = np.frombuffer(bytes(state.workspace.heartbeat), "<f4")[::2][:300]
    power = np.abs(np.frombuffer(bytes(state.workspace.fft), "<c8")).astype(float) ** 2

    def peak(first, limit, interpolate):
        index = int(first + np.argmax(power[first:limit]))
        left, center, right = power[index - 1 : index + 2]
        curvature = left - 2 * center + right
        delta = (
            np.clip(0.5 * (left - right) / curvature, -0.5, 0.5)
            if interpolate and curvature < 0
            else 0
        )
        distance = abs(np.arange(24, 103) - index)
        floor = power[24:103][(distance >= 4) & (distance <= 12)].mean()
        return dict(
            bpm=float((index + delta) * BPM),
            local_max=bool(center > max(left, right)),
            db=float(10 * np.log10(center / floor)) if center and floor else None,
            **phase_fit(phase, index + delta),
        )

    # UV01 stores squared magnitudes and linear power ratio. The host fit
    # supplies a phase angle for inspection. C flags decide all votes.
    a, b, ratio = struct.unpack_from("<3f", result, 156)
    evidence = dict(half_amplitudes=[a**0.5, b**0.5], power_ratio=ratio)
    return dict(
        rx=rx,
        cell=cell,
        abrupt=abrupt,
        usable=bool(flags & 1),
        fit=evidence,
        evidence=bool(flags & 2),
        harmonic=bool(flags & 4),
        vote=flags == 3,
        strongest=peak(24, 103, True),
        probe=peak(30, 34, False),
        power_bins_24_to_102=power[24:103].tolist(),
    )


def reference_cold(lib, words, samples):
    """Cold-start at fully observed projections. Never invent missing IQ."""
    project = lib.fp2_dss_sleep_project_packed
    project.argtypes = [C.c_void_p, C.c_void_p]
    project.restype = None
    estimate = lib.fp2_dss_sleep_measure_vitals
    estimate.argtypes = [C.c_void_p, C.c_void_p, C.c_float, C.c_uint8, C.c_void_p]
    estimate.restype = None
    state = VitalsState()
    result = C.create_string_buffer(652)
    packed = np.zeros((301, 60, 2), "<i2")
    known = np.zeros(301, bool)
    scratch = np.empty((300, 60, 2), "<f4")
    updates = []
    cold = True
    for i, row in enumerate(words):
        frame, control = map(int, row[60:62])
        if frame % 16:
            # There are 15 deposits every 16 frames and an independent
            # 16-slot cursor. Slot 300 is outside the projected window.
            slot = 285 + (frame - 1 - (frame - 1) // 16) % 16
            # At a range vote the ARM gathered the prior center, while the
            # DSP deposits the new one. SVQ1 lacks the latter on this frame.
            known[slot] = i + 1 < len(words) and (control & 255) == (
                int(words[i + 1, 61]) & 255
            )
            packed[slot] = samples[i]
            continue
        ready = known[:300].all()
        project(packed.ctypes.data, scratch.ctypes.data)
        known[:285] = known[15:300]
        known[285:300] = True  # known zeros from the actual shift
        if not ready:
            cold = True
            continue
        if cold:
            state = VitalsState()
            if not lib.fp2_dss_sleep_vitals_init(C.byref(state)):
                raise ValueError("reference workspace initialization failed")
        motion, stage = (control >> 26) & 1, (control >> 18) & 255
        estimate(C.byref(state), scratch.ctypes.data, motion, stage, result)
        bc, hc, hr, br = struct.unpack_from("<4f", result, 4)
        # Mirror the sequential float sum used for the breathing power gate.
        power = np.asarray(state.signal.breathing_power)
        band = np.cumsum(power[1:20], dtype=np.float32)[-1]
        updates.append(
            dict(
                frame=frame,
                cold_start=cold,
                heart=hr,
                heart_confidence=hc,
                breath_band_sum=float(band),
                breath_power=power.tolist(),
                breath=br,
                breath_confidence=bc,
            )
        )
        cold = False
    return updates


def residual(block):
    """90 prior physical TX1 samples and the current sample, IQ16 by receiver."""
    total = block[:-1].sum(axis=0, dtype=np.int64)
    wrapped = np.trunc(total.astype("<i2") / 90) - block[-1]
    wide = np.trunc(total / 90) - block[-1]
    return dict(
        wrapped=float(np.linalg.norm(wrapped.sum(axis=0).astype("<i2"))),
        wide=float(np.linalg.norm(wide.sum(axis=0))),
    )


def motion_checks(words, samples, witness=None):
    """Compare only recorded ranges. SVQ1/SVT1 cannot rebuild a full range vote."""
    frames = words[:, 60].astype(int)
    centers = words[:, 61] & 255
    tx = samples[:, [35, 31, 34, 30]].astype(np.int64)
    tx *= np.array([1, -1, 1, -1])[:, None]
    tx = tx.astype("<i2")
    checks = []
    for i, frame in enumerate(frames):
        if i < 96 or (frame - 1) % 96 or not np.all(centers[i - 96 : i] == centers[i]):
            continue
        indices = np.arange(i - 96, i + 1)
        cloud = indices[frames[indices] % 16 != 0]
        row = dict(frame=int(frame), center=int(centers[i]), **residual(tx[cloud]))
        if witness:
            bins, raw = witness
            if np.all(bins[cloud] == bins[i]):
                row["tracker"] = dict(center=int(bins[i]), **residual(raw[cloud]))
        checks.append(row)
    return checks


def tracker_trace(words, tracker):
    trace = np.fromfile(tracker, "<u4").reshape(-1, 7)
    if not np.array_equal(trace[:, 4:], words[:, 60:]):
        raise ValueError("SVT1/SVQ1 time or checksum mismatch")
    return 1 + (words[:, 61] >> 27), trace[:, :4].view("<i2").reshape(-1, 4, 2)


def tracker_spectra(words, bins, raw):
    """Exploratory peaks. Never unwrap through a range change or label a rate as true."""

    def band(y, lo, hi):
        fft = np.fft.rfft((y - y.mean(0)) * np.hanning(len(y))[:, None], n=8192, axis=0)
        rates = np.fft.rfftfreq(8192, 0.07) * 60
        valid = (rates >= lo) & (rates <= hi)
        p = np.abs(fft[valid]) ** 2
        peaks = rates[valid][np.argmax(p, axis=0)]
        normalized = p / np.maximum(p.sum(axis=0), 1e-30)
        return dict(
            per_rx=[
                float(v) if power else None for v, power in zip(peaks, p.sum(axis=0))
            ],
            combined=float(rates[valid][normalized.mean(axis=1).argmax()])
            if p.any()
            else None,
        )

    out = []
    for segment in np.split(np.arange(len(words)), np.flatnonzero(np.diff(bins)) + 1):
        if len(segment) < 300:
            continue
        iq = raw[segment, :, 1] + 1j * raw[segment, :, 0]
        step = np.angle(iq[1:] * np.conj(iq[:-1]))
        out.append(
            dict(
                first=int(words[segment[0], 60]),
                frames=len(segment),
                bin=int(bins[segment[0]]),
                magnitude_breath=band(np.abs(iq), 8, 25),
                phase_step_breath=band(step, 8, 25),
                phase_step_heart=band(step, 40, 120),
                heart_thirds=[band(y, 40, 120) for y in np.array_split(step, 3)],
            )
        )
    return out


def tracker_windows(lib, words, bins, raw):
    # Independent TX1 only. Mask unrecorded cells from the strongest-cell
    # search. The resulting votes describe a counterfactual, never the wire.
    result = []
    state = VitalsState()
    record = C.create_string_buffer(652)
    cardiac = lib.fp2_dss_sleep_cardiac
    cardiac.argtypes = [
        C.c_void_p,
        C.c_void_p,
        C.c_uint,
        C.c_float,
        C.c_uint8,
        C.c_void_p,
    ]
    cardiac.restype = None
    for i in range(299, len(words)):
        frame, control = map(int, words[i, 60:62])
        if frame % 16 or not np.all(bins[i - 299 : i] == bins[i]):
            continue
        window = np.zeros((300, 60, 2), "<f4")
        window[:, [11, 7, 10, 6]] = raw[i - 299 : i + 1]
        center = int(bins[i])
        if (
            not result
            or result[-1]["frame"] != frame - 16
            or result[-1]["center"] != center
        ):
            if not lib.fp2_dss_sleep_vitals_init(C.byref(state)):
                raise ValueError("tracker workspace initialization failed")
        activity, stage = (control >> 26) & 1, (control >> 18) & 255
        cardiac(C.byref(state), window.ctypes.data, 300, activity, stage, record)
        confidence, rate = struct.unpack_from("<2f", record, 8)
        result.append(
            dict(
                frame=frame,
                center=center,
                activity=activity,
                stage=stage,
                heart=rate,
                confidence=confidence,
                receivers=[receiver(lib, window, rx, stage) for rx in range(4)],
            )
        )
    return result


def consensus_only(updates, require_snr):
    """What would agreement alone promote, without the per-RX rejection gates?"""
    previous = None
    consecutive = 0
    selected = 0
    accepted = []
    for row in updates:
        if previous != row["frame"] - 16:
            consecutive = 0
        previous = row["frame"]
        votes = [
            r["strongest"]["bpm"]
            for r in row["receivers"]
            if not require_snr or (r["strongest"]["db"] or 0) > 10 * np.log10(8)
        ]
        clusters = [[v for v in votes if 0 <= v - low < 3] for low in votes]
        size = max(map(len, clusters), default=0)
        means = [sum(v) / size for v in clusters if len(v) == size]
        if size < 2 or any(abs(v - means[0]) >= 3 for v in means):
            consecutive = 0
            continue
        consecutive = consecutive + 1 if abs(selected - means[0]) < 3 else 1
        selected = means[0]
        if consecutive >= 3 and row["stage"] and not row["activity"]:
            accepted.append(dict(frame=previous, center=row["center"], bpm=selected))
    return accepted


def audit(lib, path, tracker=None):
    primary = rehearsal.quiet_replay(lib, path)
    words = np.fromfile(path, "<u4").reshape(-1, 63)
    samples = words[:, :60].view("<i2").reshape(-1, 60, 2)
    for step in primary["updates"]:
        index = step["frame"] - primary["first_frame"]
        window = samples[index - 299 : index + 1].astype("<f4")
        step["receivers"] = [
            receiver(lib, window, rx, step["stage"]) for rx in range(4)
        ]
    witness = tracker_trace(words, tracker) if tracker else None
    return dict(
        cardiac=primary,
        reference_cold=reference_cold(lib, words, samples),
        agreement_only=consensus_only(primary["updates"], False),
        agreement_and_snr=consensus_only(primary["updates"], True),
        motion=motion_checks(words, samples, witness),
        spectra=tracker_spectra(words, *witness) if witness else [],
        tracker=tracker_windows(lib, words, *witness) if witness else [],
    )
