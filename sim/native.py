"""Compile the checked-out firmware, never a copy; own each run's native state."""

from pathlib import Path
from tools.build.source_paths import FirmwareSources
import ctypes as C
import hashlib
import os
import subprocess
import tempfile
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
FW = FirmwareSources(ROOT)
COMPONENTS = ROOT / "esp32/components/fp2"
KERNELS = (
    "dss_frame dss_angle dss_cfar dss_cube dss_direction dss_doppler "
    "dss_points dss_steering dss_range mailbox radar_antenna radar posture person_detection "
    "host_link mss_settings mss_person_asset mss_fall mss_fall_presence"
).split()


def calibration_record(coefficients=None):
    z = np.ones(12, dtype=complex) if coefficients is None else np.asarray(coefficients)
    if z.shape != (12,) or not np.isfinite(z).all():
        raise ValueError("12 finite complex calibration coefficients required")
    payload = np.stack((z.imag, z.real), axis=-1).astype("<f4").tobytes()
    crc = 65535
    for byte in payload:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    return payload + crc.to_bytes(2, "big")


class Native:
    def __init__(
        self,
        record=None,
        *,
        capon_lags=None,
        diagnostics=False,
        weak_static=None,
        static_elevation_groups=False,
        static_coherent_chirps=1,
        static_proposal_filter=False,
    ):
        self.capon_lags = True if capon_lags is None else bool(capon_lags)
        self.temp = tempfile.TemporaryDirectory(prefix="radar-sim-")
        sources = [ROOT / "sim/harness.c", *(FW / (k + ".c") for k in KERNELS)]
        flags = (
            [] if capon_lags is None else [f"-DFP2_DSS_CAPON_LAGS={int(capon_lags)}"]
        )
        # No override means the firmware product default. Any static-view
        # option selects the supplemental view explicitly.
        if (
            weak_static is not None
            or static_elevation_groups
            or static_coherent_chirps != 1
            or static_proposal_filter
        ):
            flags.append(f"-DFP2_DSS_WEAK_STATIC={int(bool(weak_static))}")
        self.weak_static = weak_static
        if static_elevation_groups:
            flags.append("-DFP2_DSS_STATIC_ELEVATION_GROUPS=1")
        if static_coherent_chirps not in (1, 8):
            raise ValueError("static_coherent_chirps must be 1 or 8")
        if static_coherent_chirps != 1:
            flags.append(f"-DFP2_DSS_STATIC_COHERENT_CHIRPS={static_coherent_chirps}")
        if static_proposal_filter:
            flags.append("-DFP2_DSS_STATIC_PROPOSAL_FILTER=1")
        self.static_proposal_filter = bool(static_proposal_filter)
        self.static_coherent_chirps = static_coherent_chirps
        self.static_elevation_groups = bool(static_elevation_groups)
        if diagnostics:
            sources.append(ROOT / "sim/probe.c")
        self.fingerprint = hashlib.sha256(
            b"".join(p.read_bytes() for p in sources + FW.headers())
            + repr(flags).encode()
        ).hexdigest()
        path = Path(self.temp.name) / "bench.dylib"
        compiler = [
            os.environ.get("CC", "cc"),
            "-std=c11",
            "-O2" if diagnostics else "-O3",
            "-fPIC",
            "-ffp-contract=off",
            "-Wall",
            "-Wextra",
            "-Werror",
            *FW.include_flags(),
            "-I",
            str(COMPONENTS),
            *flags,
        ]
        if diagnostics:
            # The probe wraps these kernels; compile each under its wrapped name.
            renames = {
                "dss_angle.c": [
                    "-Dfp2_dss_range_angle_spectrum=sim_native_spectrum",
                    "-Dfp2_dss_estimate_direction=sim_native_direction",
                ],
                "dss_cfar.c": ["-Dfp2_dss_cfar=sim_native_cfar"],
                "dss_points.c": ["-Dfp2_dss_format_point=sim_native_format_point"],
            }
            objects = []
            for i, source in enumerate(sources):
                obj = Path(self.temp.name) / f"{i}.o"
                rename = renames.get(source.name, [])
                subprocess.run(
                    [*compiler, *rename, "-c", str(source), "-o", str(obj)], check=True
                )
                objects.append(str(obj))
            self.command = [compiler[0], "-shared", *objects, "-lm", "-o", str(path)]
        else:
            self.command = [
                *compiler,
                "-shared",
                *map(str, sources),
                "-lm",
                "-o",
                str(path),
            ]
        subprocess.run(self.command, check=True)
        self.lib = C.CDLL(str(path))
        self.lib.sim_create.argtypes = [C.c_void_p]
        self.lib.sim_create.restype = C.c_void_p
        self.lib.sim_destroy.argtypes = [C.c_void_p]
        self.lib.sim_range.argtypes = [C.c_void_p, C.c_void_p, C.c_void_p]
        self.lib.sim_frame.argtypes = [
            C.c_void_p,
            C.c_void_p,
            C.c_uint,
            C.c_void_p,
            C.c_void_p,
            C.c_void_p,
        ]
        self.lib.sim_track.argtypes = [
            C.c_void_p,
            C.c_void_p,
            C.c_uint,
            C.c_uint,
            C.c_uint,
            C.c_void_p,
            C.c_void_p,
        ]
        self.lib.sim_mss_diagnostic.argtypes = [C.c_void_p] * 4
        self.lib.sim_mss_configure.argtypes = [C.c_void_p, C.c_void_p, C.c_size_t]
        self.lib.sim_mss_configuration.argtypes = [C.c_void_p, C.c_void_p, C.c_void_p]
        self.lib.sim_mss_configuration.restype = C.c_uint
        self.lib.sim_mss_occupied.argtypes = [C.c_void_p]
        self.lib.sim_mss_project_truth.argtypes = [
            C.c_void_p,
            C.c_void_p,
            C.c_size_t,
            C.c_void_p,
        ]
        self.lib.sim_mss_truth_zones.argtypes = [C.c_void_p, C.c_void_p, C.c_size_t]
        self.lib.sim_mss_truth_zones.restype = C.c_uint32
        self.lib.sim_mss_command.argtypes = [C.c_void_p, C.c_void_p, C.c_size_t]
        self.lib.sim_mss_uart.argtypes = [C.c_void_p, C.c_void_p]
        self.lib.sim_mss_learning.argtypes = [C.c_void_p] * 6
        self.lib.sim_geometry.argtypes = [C.c_void_p, C.c_void_p]
        self.lib.sim_dss_state.argtypes = [C.c_void_p] * 5
        self.lib.sim_dss_restore.argtypes = [C.c_void_p] * 4 + [C.c_uint]
        self.lib.sim_dss_replay.argtypes = [
            C.c_void_p,
            C.c_void_p,
            C.c_uint,
            C.c_uint,
            C.c_uint,
            C.c_void_p,
            C.c_void_p,
        ]
        self.lib.sim_dss_heatmap.argtypes = [C.c_void_p] * 3
        self.az = np.empty(12, np.int8)
        self.el = np.empty(12, np.int8)
        self.lib.sim_geometry(self.az.ctypes.data, self.el.ctypes.data)
        self.diagnostics = diagnostics
        if diagnostics:
            self.lib.sim_probe_spectra.restype = C.POINTER(C.c_float)
            self.lib.sim_probe_hits.restype = C.POINTER(C.c_uint)
            self.lib.sim_probe_directions.restype = C.c_void_p
            self.lib.sim_probe_direction_count.restype = C.c_uint
            self.lib.sim_probe_direction_dropped.restype = C.c_uint
            self.lib.sim_probe_direction_size.restype = C.c_uint
            self.lib.sim_probe_formatted.restype = C.c_void_p
            self.lib.sim_probe_formatted_count.restype = C.c_uint
        self.reset(record)

    def reset(self, record=None):
        record = calibration_record() if record is None else record
        if len(record) != 98:
            raise ValueError("calibration record must be 98 bytes")
        handle = self.lib.sim_create(C.cast(C.c_char_p(record), C.c_void_p))
        if not handle:
            raise ValueError("invalid calibration record")
        if getattr(self, "handle", None):
            self.lib.sim_destroy(self.handle)
        self.record, self.handle = record, handle

    def range(self, adc):
        adc = self._input(adc, (72, 12, 256, 2))
        cube = np.empty((212, 72, 12, 2), dtype="<i2")
        if self.lib.sim_range(self.handle, adc.ctypes.data, cube.ctypes.data):
            raise RuntimeError("range FFT failed")
        return cube

    @staticmethod
    def _input(data, shape):
        if data.shape != shape or data.dtype != np.dtype("<i2"):
            raise ValueError(f"expected little-endian IQ16 {shape}")
        return np.ascontiguousarray(data)

    def frame(self, cube, number, mode=2):
        cube = self._input(cube, (212, 72, 12, 2))
        points = np.empty((1024, 5), np.float32)
        tracks = np.empty((16, 7), np.float32)
        counts = np.zeros(4, np.uint32)
        if self.diagnostics:
            self.lib.sim_probe_reset()
        if mode == 2:
            status = self.lib.sim_frame(
                self.handle,
                cube.ctypes.data,
                number,
                points.ctypes.data,
                tracks.ctypes.data,
                counts.ctypes.data,
            )
        else:
            bank, message = self.replay_dss(cube, number, mode, 0x7E1000)
            split = np.frombuffer(message[8:16], "<u4")
            points[: sum(split)] = bank[: sum(split)]
            status = self.lib.sim_track(
                self.handle,
                bank.ctypes.data,
                int(split[0]),
                int(split[1]),
                number,
                tracks.ctypes.data,
                counts.ctypes.data,
            )
        if status:
            raise RuntimeError(f"firmware frame rejected: {status}")
        self.last_counts = counts.copy()
        return (
            points[: sum(counts[:2])].copy(),
            tracks[: counts[2]].copy(),
            int(counts[3]),
        )

    def probe(self, *, spectra=True):
        """Copies of ordered coarse spectra and (pass, range, angle) CFAR hits."""
        if not self.diagnostics:
            raise ValueError("diagnostics were not enabled")
        counts = np.zeros(2, np.uint32)
        self.lib.sim_probe_counts(counts.ctypes.data_as(C.POINTER(C.c_uint)))
        values = (
            np.ctypeslib.as_array(self.lib.sim_probe_spectra(), shape=(636, 203))
            if spectra
            else None
        )
        hits = np.ctypeslib.as_array(self.lib.sim_probe_hits(), shape=(2048, 3))
        return values[: counts[0]].copy() if spectra else None, hits[: counts[1]].copy()

    def point_probe(self):
        """Point formatting before supplemental deduplication, with source view."""
        if not self.diagnostics:
            raise ValueError("diagnostics were not enabled")
        dtype = np.dtype([("pass", "<u4"), ("coarse", "<u4"), ("point", "<f4", (5,))])
        count = self.lib.sim_probe_formatted_count()
        return np.frombuffer(
            C.string_at(self.lib.sim_probe_formatted(), count * dtype.itemsize), dtype
        ).copy()

    def direction_probe(self):
        """Ordered fine-search calls, copied from optional host diagnostics.

        Complex values are float32 (imaginary, real) pairs. For rejected
        projection only direction[1] (elevation) is defined; the other two
        output fields are zero, without observing the caller's unwritten data.
        """
        if not self.diagnostics:
            raise ValueError("diagnostics were not enabled")
        if self.lib.sim_probe_direction_dropped():
            raise RuntimeError(
                "fine diagnostic record capacity exceeded; reset the probe before each frame"
            )
        dtype = np.dtype(
            [
                ("coarse", "<u4"),
                ("count", "<u4"),
                ("inverted", "<u4"),
                ("accepted", "<u4"),
                ("grid", "<f4", (4,)),
                ("packed", "<f4", (78, 2)),
                ("azimuth", "<f4", (12, 2)),
                ("elevation", "<f4", (107, 12, 2)),
                ("direction", "<f4", (3,)),
                ("weights", "<f4", (12, 2)),
                ("spectrum", "<f4", (107,)),
            ]
        )
        if dtype.itemsize != self.lib.sim_probe_direction_size():
            raise RuntimeError("fine diagnostic record layout mismatch")
        size = self.lib.sim_probe_direction_count() * dtype.itemsize
        return np.frombuffer(
            C.string_at(self.lib.sim_probe_directions(), size), dtype
        ).copy()

    def close(self):
        if self.handle:
            self.lib.sim_destroy(self.handle)
            self.handle = None
        self.temp.cleanup()

    def dss_state(self):
        history = np.empty((212, 12, 8, 2), dtype="<i2")
        conditioned = np.empty((12, 64, 2), dtype="<i2")
        antenna = np.empty(124, dtype="u1")
        oldest = C.c_uint()
        self.lib.sim_dss_state(
            self.handle,
            history.ctypes.data,
            conditioned.ctypes.data,
            antenna.ctypes.data,
            C.byref(oldest),
        )
        return history, conditioned, antenna.tobytes(), oldest.value

    def restore_dss(self, history, conditioned, antenna, oldest):
        history = self._input(history, (212, 12, 8, 2))
        conditioned = self._input(conditioned, (12, 64, 2))
        if len(antenna) != 124:
            raise ValueError("active antenna state must be 124 bytes")
        data = C.create_string_buffer(antenna)
        if self.lib.sim_dss_restore(
            self.handle, history.ctypes.data, conditioned.ctypes.data, data, oldest
        ):
            raise ValueError("bad history ring cursor")

    def replay_dss(self, cube, number, mode, point_base):
        cube = self._input(cube, (212, 72, 12, 2))
        if self.diagnostics:
            self.lib.sim_probe_reset()
        points = np.empty((130, 5), dtype="<f4")
        message = np.empty(136, dtype="u1")
        if self.lib.sim_dss_replay(
            self.handle,
            cube.ctypes.data,
            number,
            mode,
            point_base,
            points.ctypes.data,
            message.ctypes.data,
        ):
            raise RuntimeError("recorded DSS frame rejected")
        return points, message.tobytes()

    def dss_heatmap(self):
        heatmap = np.empty((203, 212), dtype="<f4")
        peaks = np.empty(212, dtype="<f4")
        self.lib.sim_dss_heatmap(self.handle, heatmap.ctypes.data, peaks.ctypes.data)
        return heatmap, peaks
