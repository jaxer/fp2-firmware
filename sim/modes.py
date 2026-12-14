"""Stateful fall/sleep worker seams; range cubes are supplied, not synthesized here."""

from pathlib import Path
import ctypes as C
import os
import subprocess
import tempfile
import numpy as np
from .native import ROOT, FW, calibration_record


class Profile(C.Structure):
    _fields_ = [
        ("range_step", C.c_float),
        ("velocity_step", C.c_float),
        ("stationary_bins", C.c_uint16),
        ("positive_phase", C.c_uint8),
        ("negative_phase", C.c_uint8),
    ]


class Modes:
    """One instance owns a separately compiled library and its fall static workspace.

    A fall model is mandatory unless zero_model=True is explicitly requested for
    pipeline bring-up. Zero-model scores have no classification meaning. Sleep
    requires the DPM-derived profile; no normal-mode waveform is substituted.
    """

    def __init__(
        self, *, fall_model=None, zero_model=False, sleep_profile=None, record=None
    ):
        if fall_model is None and not zero_model and sleep_profile is None:
            raise ValueError("supply fall_model, explicit zero_model, or sleep_profile")
        self.temp = tempfile.TemporaryDirectory(prefix="radar-modes-")
        self.fall = self.sleep = None
        shared = "dss_angle dss_cube dss_direction dss_doppler dss_range dss_points dss_steering dss_cfar mailbox radar_antenna".split()
        sources = [
            ROOT / "sim/modes_native.c",
            *(FW / (n + ".c") for n in shared),
            *sorted(FW.glob("dss_fall_*.c")),
            *(
                p
                for p in sorted(FW.glob("dss_sleep_*.c"))
                if p.stem not in ("dss_sleep_app", "dss_sleep_result")
            ),
        ]
        path = Path(self.temp.name) / "modes.dylib"
        try:
            subprocess.run(
                [
                    os.environ.get("CC", "cc"),
                    "-std=c11",
                    "-O2",
                    "-ffp-contract=off",
                    "-fPIC",
                    "-shared",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    *FW.include_flags(),
                    *map(str, sources),
                    "-lm",
                    "-o",
                    str(path),
                ],
                check=True,
            )
            self.lib = C.CDLL(str(path))
            for name in ("fall_create", "sleep_create"):
                fn = getattr(self.lib, "sim_modes_" + name)
                fn.argtypes = [C.c_void_p, C.c_void_p]
                fn.restype = C.c_void_p
            self.lib.sim_modes_destroy.argtypes = [C.c_void_p]
            self.lib.sim_modes_fall_step.argtypes = [
                C.c_void_p,
                C.c_void_p,
                C.c_uint,
                C.c_void_p,
                C.c_void_p,
                C.c_void_p,
            ]
            self.lib.sim_modes_sleep_step.argtypes = [C.c_void_p] * 5
            self.lib.sim_modes_sleep_step.restype = C.c_uint
            self.lib.sim_modes_sleep_vitals.argtypes = [
                C.c_void_p,
                C.c_void_p,
                C.c_float,
                C.c_uint,
                C.c_void_p,
            ]
            record = calibration_record() if record is None else record
            if len(record) != 98:
                raise ValueError("calibration record must be 98 bytes")
            payload = C.c_char_p(record)
            if fall_model is not None or zero_model:
                model = None
                if fall_model is not None:
                    model = np.ascontiguousarray(fall_model, dtype="<f4").reshape(-1)
                    if model.nbytes != 26968 or not np.isfinite(model).all():
                        raise ValueError(
                            "fall model must contain 6742 finite float32 values in firmware order"
                        )
                self.fall = self.lib.sim_modes_fall_create(
                    None if model is None else model.ctypes.data, payload
                )
                if not self.fall:
                    raise ValueError("fall initialization rejected calibration")
            if sleep_profile is not None:
                profile = Profile(**sleep_profile)
                if not (
                    np.isfinite(profile.range_step)
                    and profile.range_step > 0
                    and np.isfinite(profile.velocity_step)
                    and profile.velocity_step > 0
                    and profile.positive_phase < 3
                    and profile.negative_phase < 3
                    and profile.positive_phase != profile.negative_phase
                ):
                    raise ValueError("invalid sleep DPM profile")
                self.sleep = self.lib.sim_modes_sleep_create(C.byref(profile), payload)
                if not self.sleep:
                    raise ValueError("sleep initialization rejected calibration")
        except BaseException:
            self.close()
            raise

    @staticmethod
    def _cube(cube, shape):
        if cube.shape != shape or cube.dtype != np.dtype("<i2"):
            raise ValueError(f"expected IQ16 {shape}")
        return np.ascontiguousarray(cube)

    def fall_frame(self, cube, number):
        if not self.fall:
            raise ValueError("fall model was not enabled")
        cube = self._cube(cube, (72, 12, 80, 2))
        points, counts, metrics = (
            np.empty((130, 5), np.float32),
            np.zeros(2, np.uint32),
            np.empty(82, np.float32),
        )
        if self.lib.sim_modes_fall_step(
            self.fall,
            cube.ctypes.data,
            number,
            points.ctypes.data,
            counts.ctypes.data,
            metrics.ctypes.data,
        ):
            raise RuntimeError("fall frame rejected")
        return points[: sum(counts)].copy(), counts, metrics

    def sleep_frame(self, cube):
        if not self.sleep:
            raise ValueError("sleep profile was not enabled")
        cube = self._cube(cube, (2, 128, 48, 12, 2))
        points, quality, heatmap = (
            np.empty((750, 4), np.float32),
            np.empty((750, 2), np.int16),
            np.empty((187, 128), np.float32),
        )
        n = self.lib.sim_modes_sleep_step(
            self.sleep,
            cube.ctypes.data,
            points.ctypes.data,
            quality.ctypes.data,
            heatmap.ctypes.data,
        )
        return points[:n].copy(), quality[:n].copy(), heatmap

    def sleep_vitals(self, iq, *, activity=0.0, qualifier=0):
        if not self.sleep:
            raise ValueError("sleep profile was not enabled")
        iq = np.ascontiguousarray(iq, dtype="<f4")
        if iq.shape != (300, 5, 12, 2):
            raise ValueError("expected float32 Im/Re history (300, 5, 12, 2)")
        record = np.empty(652, np.uint8)
        self.lib.sim_modes_sleep_vitals(
            self.sleep, iq.ctypes.data, activity, qualifier, record.ctypes.data
        )
        return record

    def close(self):
        for field in ("fall", "sleep"):
            handle = getattr(self, field, None)
            if handle:
                self.lib.sim_modes_destroy(handle)
                setattr(self, field, None)
        self.temp.cleanup()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
