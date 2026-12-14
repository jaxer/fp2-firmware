"""Versioned directory recording: manifest.json + one memory-mappable frames.npy."""

import json
from pathlib import Path
import numpy as np
from .model import Waveform

CAPTURE_PHASE_RECORD = 1
CAPTURE_CAPON_LAGS = 2
CAPTURE_RATIO_SNR = 4  # ratio SNR and 0.03 fine loading; always set by current firmware
CAPTURE_WEAK_STATIC = 8
CAPTURE_KNOWN_FLAGS = 63  # bit 4: MSS flight sidecar; bit 5: explicitly blocking raw


def capture_native_options(header):
    """Simulator build options that reproduce the recorded numerical path."""
    flags = header["flags"]
    if not isinstance(flags, int) or flags < 0 or flags & ~CAPTURE_KNOWN_FLAGS:
        raise ValueError("unsupported capture flags")
    if not flags & CAPTURE_RATIO_SNR:
        raise ValueError(
            "capture predates the ratio-SNR frame profile; replay is not supported"
        )
    return dict(
        capon_lags=bool(flags & CAPTURE_CAPON_LAGS),
        weak_static=bool(flags & CAPTURE_WEAK_STATIC),
    )


def capture_flags_for_native(native, *, phase_record=False):
    """Only complete, representable kernel presets may claim exact capture replay."""
    if native.weak_static is None:
        raise ValueError("capture replay requires explicit weak_static selection")
    weak = bool(native.weak_static)
    if native.static_coherent_chirps not in (1, 8) or (
        not weak
        and (
            native.static_elevation_groups
            or native.static_coherent_chirps != 1
            or native.static_proposal_filter
        )
    ):
        raise ValueError("capture flags cannot represent experimental DSS overrides")
    return (
        (CAPTURE_PHASE_RECORD if phase_record else 0)
        | (CAPTURE_CAPON_LAGS if native.capon_lags else 0)
        | CAPTURE_RATIO_SNR
        | (CAPTURE_WEAK_STATIC if weak else 0)
    )


class Recording:
    def __init__(self, path):
        self.path = Path(path)
        self.meta = json.loads((self.path / "manifest.json").read_text())
        version = self.meta["version"]
        if version not in (1, 2) or self.meta["kind"] not in ("adc", "cube"):
            raise ValueError("unsupported recording version/kind")
        self.kind = self.meta["kind"]
        # A foreign waveform cannot silently use this fixed-profile firmware.
        expected = Waveform.firmware().metadata()
        for key, value in expected.items():
            recorded = self.meta["waveform"][key]
            if isinstance(value, tuple):
                if list(value) != recorded:
                    raise ValueError(f"waveform mismatch: {key}")
            elif not np.isclose(value, recorded, rtol=1e-10, atol=1e-12):
                raise ValueError(f"waveform mismatch: {key}")
        self.record = bytes.fromhex(self.meta["calibration_hex"])
        self.frames = np.load(
            self.path / "frames.npy", mmap_mode="r", allow_pickle=False
        )
        shape = (72, 12, 256, 2) if self.kind == "adc" else (212, 72, 12, 2)
        if self.frames.dtype != np.dtype("<i2") or self.frames.shape[1:] != shape:
            raise ValueError("bad frame dtype/shape")
        self.numbers = self.meta["frame_numbers"]
        if len(self.numbers) != len(self.frames) or any(
            b <= a for a, b in zip(self.numbers, self.numbers[1:])
        ):
            raise ValueError("frame numbers must be increasing and match data length")
        if any(b != a + 1 for a, b in zip(self.numbers, self.numbers[1:])):
            raise ValueError(
                "gapped recordings need an explicit history/reset policy; unsupported"
            )
        if version == 1:
            if self.meta.get("history") != "reset":
                raise ValueError("v1 requires acquisition from reset (history=reset)")
        else:
            if (
                self.kind != "cube"
                or len(self.frames) != 1
                or self.meta.get("history") != "snapshot"
            ):
                raise ValueError(
                    "v2 requires one independent cube with pre-frame state"
                )
            from tools.bench.radar_capture_extract import decode_header

            header = decode_header((self.path / "capture-header.bin").read_bytes())
            if self.meta["capture"] != header:
                raise ValueError(
                    "recording metadata disagrees with original capture header"
                )
            capture_native_options(header)
            self.history = np.load(self.path / "history.npy", allow_pickle=False)
            self.conditioned = np.load(
                self.path / "conditioned.npy", allow_pickle=False
            )
            if (
                self.history.dtype != np.dtype("<i2")
                or self.history.shape != (212, 12, 8, 2)
                or self.conditioned.dtype != np.dtype("<i2")
                or self.conditioned.shape != (12, 64, 2)
            ):
                raise ValueError("bad DSS history/conditioned snapshot shape")

        self.truth = None
        if (self.path / "truth.json").exists():
            frames = json.loads((self.path / "truth.json").read_text())
            if len(frames) != len(self.frames):
                raise ValueError("truth length must match frames")
            self.truth = []
            for frame in frames:
                truth = {
                    int(identity): np.asarray(position, dtype=float)
                    for identity, position in frame.items()
                }
                if any(
                    p.shape != (3,) or not np.isfinite(p).all() for p in truth.values()
                ):
                    raise ValueError("truth positions must be finite xyz centres")
                self.truth.append(truth)


def write(path, frames, kind, calibration, numbers, provenance):
    path = Path(path)
    path.mkdir(parents=True, exist_ok=False)
    np.save(path / "frames.npy", frames, allow_pickle=False)
    (path / "manifest.json").write_text(
        json.dumps(
            dict(
                version=1,
                kind=kind,
                history="reset",
                waveform=Waveform.firmware().metadata(),
                calibration_hex=calibration.hex(),
                frame_numbers=list(numbers),
                provenance=provenance,
            ),
            indent=2,
        )
        + "\n"
    )
