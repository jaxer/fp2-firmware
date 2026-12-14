"""Compare the exact and lag-folded kernels on identical, seeded simulated cubes.

python3 -m sim.capon --output .tools/capon-comparison.json
Both builds use -O2 -ffp-contract=off. No device or persistent firmware state.
"""

import argparse
import ctypes as C
import hashlib
import json
from pathlib import Path
import time
import numpy as np
from .native import Native, calibration_record
from .model import Simulator, Effects, Waveform
from .scenarios import SCENARIOS
from .metrics import Scorer


class Error:
    def __init__(self):
        self.count = self.nonfinite = 0
        self.maximum = self.squares = 0.0

    def add(self, before, after):
        a, b = np.asarray(before, float), np.asarray(after, float)
        finite = np.isfinite(a) & np.isfinite(b) & (a != 0)
        self.nonfinite += int(np.count_nonzero(~finite & (a != b)))
        error = np.abs((b[finite] - a[finite]) / a[finite])
        if error.size:
            self.count += error.size
            self.maximum = max(self.maximum, float(error.max()))
            self.squares += float(np.sum(error * error))

    def result(self):
        return dict(
            values=self.count,
            max_relative=self.maximum,
            rms_relative=(self.squares / self.count) ** 0.5 if self.count else 0.0,
            nonfinite_differences=self.nonfinite,
        )


def steering(native, rotated):
    out = np.empty((203, 12, 2), np.float32)
    native.lib.sim_steering.argtypes = [C.c_void_p, C.c_uint, C.c_void_p]
    native.lib.sim_steering(native.handle, rotated, out.ctypes.data)
    return out


def evaluate(native, packed, rows, inverted=True):
    out = np.empty(203, np.float32)
    native.lib.sim_native_spectrum.argtypes = [
        C.c_void_p,
        C.c_void_p,
        C.c_uint16,
        C.c_bool,
        C.c_size_t,
        C.c_void_p,
    ]
    native.lib.sim_native_spectrum.restype = C.c_float
    peak = native.lib.sim_native_spectrum(
        packed.ctypes.data, rows.ctypes.data, 203, inverted, 1, out.ctypes.data
    )
    assert peak == np.maximum(out, 0).max() or np.isnan(peak)
    return out


def packed(matrix):
    z = matrix[np.triu_indices(12)]
    return np.stack((z.imag, z.real), axis=-1).astype(np.float32)


def calibrations(native, rng):
    # Read the production fallback through its public loader, not a copied list.
    buffer = np.empty(25, np.float32)
    native.lib.fp2_radar_load_phase_record.argtypes = [
        C.c_void_p,
        C.c_size_t,
        C.c_void_p,
    ]
    native.lib.fp2_radar_load_phase_record(None, 0, buffer.ctypes.data)
    fallback = buffer[2::2] + 1j * buffer[1::2]
    return dict(
        unity=np.ones(12),
        fallback=fallback,
        random_phase=np.exp(1j * rng.uniform(-np.pi, np.pi, 12)),
    )


def manifold(native, coefficients):
    result = {}
    x = native.az.astype(int)
    i, j = np.triu_indices(12, 1)
    for name, calibration in coefficients.items():
        native.reset(calibration_record(calibration))
        for rotated in (False, True):
            rows = steering(native, rotated)
            z = rows[:, :, 1].astype(float) + 1j * rows[:, :, 0]
            products = np.conj(z[:, i]) * z[:, j]
            # Count literal identical products, not merely equal geometric lags.
            unique = len({v.tobytes() for v in products.T.copy()})
            anchor = z[101]
            h = np.conj(z[:, 6] / anchor[6])
            lag = x[j] - x[i]
            phase = h[:, None] ** np.abs(lag)
            # The implementation conjugate-folds negative lags. This equals
            # h**(-k) only for the ideal unit phasor, not its stored float ratio.
            phase[:, lag < 0] = phase[:, lag < 0].conj()
            model = np.conj(anchor[i]) * anchor[j] * phase
            error = np.abs(products - model) / np.maximum(np.abs(products), 1e-30)
            result[f"{name}/{int(rotated)}"] = dict(
                unique_pair_products=unique,
                max_pair_relative=float(error.max()),
                rms_pair_relative=float(np.sqrt(np.mean(error**2))),
            )
    return result


def random_covariances(exact, lags, coefficients, seed):
    rng = np.random.default_rng(seed)
    result = {}
    for name, calibration in coefficients.items():
        for n in (exact, lags):
            n.reset(calibration_record(calibration))
        for rotated in (False, True):
            rows = steering(exact, rotated)
            for condition in (1, 10, 100, 1000, 10000, 1e6, 1e8):
                error, peaks, identical = Error(), 0, 0
                for _ in range(100):
                    q, _ = np.linalg.qr(
                        rng.normal(size=(12, 12)) + 1j * rng.normal(size=(12, 12))
                    )
                    matrix = (q * np.geomspace(1, 1 / condition, 12)) @ q.conj().T
                    p = packed(matrix)
                    a, b = (evaluate(n, p, rows) for n in (exact, lags))
                    error.add(a, b)
                    identical += int(np.array_equal(a, b))
                    peaks += int(np.argmax(a) != np.argmax(b))
                result[f"{name}/{int(rotated)}/{condition:g}"] = dict(
                    cases=100,
                    identical=identical,
                    peak_bin_differences=peaks,
                    **error.result(),
                )
    return result


def suite(exact, lags, seed, max_frames=None):
    result = dict(
        seed=seed,
        waveform=Waveform.firmware().metadata(),
        effects=vars(Effects()),
        firmware=dict(exact=exact.fingerprint, lags=lags.fingerprint),
        truncated=max_frames is not None,
        scenarios={},
    )
    for scenario in SCENARIOS:
        for n in (exact, lags):
            n.reset()
        sim = Simulator(exact, seed, Effects())
        scores, error = [Scorer(), Scorer()], Error()
        different_frames = different_hits = ordered_hits = peak_bins = 0
        points_changed = tracks_changed = zones_changed = 0
        count = round(scenario.duration / sim.w.frame_s)
        if max_frames is not None:
            count = min(count, max_frames)
        start = time.monotonic()
        for frame in range(count):
            t = frame * sim.w.frame_s
            scatterers, truth = scenario.scene(t)
            cube = exact.range(sim.adc(scatterers, t, walls=((0, -3.0), (2, -1.0))))
            outputs, observations = [], []
            for n, score in zip((exact, lags), scores):
                output = n.frame(cube, frame)
                score.add(t, truth, *output)
                outputs.append(output)
                observations.append(n.probe())
            (a, ah), (b, bh) = observations
            error.add(a, b)
            peak_bins += int(
                np.count_nonzero(np.argmax(a, axis=1) != np.argmax(b, axis=1))
            )
            ordered_hits += len(ah)
            if not np.array_equal(ah, bh):
                different_frames += 1
                different_hits += len(set(map(tuple, ah)) ^ set(map(tuple, bh)))
            points_changed += int(not np.array_equal(outputs[0][0], outputs[1][0]))
            tracks_changed += int(not np.array_equal(outputs[0][1], outputs[1][1]))
            zones_changed += int(outputs[0][2] != outputs[1][2])
            if frame and frame % 1000 == 0:
                print(f"{scenario.name}: {frame}/{count}", flush=True)
        result["scenarios"][scenario.name] = dict(
            frames=count,
            seconds=time.monotonic() - start,
            spectrum=error.result(),
            spectrum_peak_bin_differences=peak_bins,
            exact_hits=ordered_hits,
            cfar_different_frames=different_frames,
            cfar_hit_symmetric_difference=different_hits,
            points_different_frames=points_changed,
            tracks_different_frames=tracks_changed,
            zones_different_frames=zones_changed,
            exact=scores[0].result(),
            lags=scores[1].result(),
        )
        print(scenario.name, json.dumps(result["scenarios"][scenario.name]), flush=True)
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", required=True)
    p.add_argument("--seed", type=int, default=6843)
    p.add_argument(
        "--max-frames", type=int, help="partial diagnostic only; not a full suite"
    )
    p.add_argument("--skip-random", action="store_true")
    args = p.parse_args()
    exact, lags = (
        Native(weak_static=False, capon_lags=False, diagnostics=True),
        Native(weak_static=False, capon_lags=True, diagnostics=True),
    )
    try:
        coefficients = calibrations(exact, np.random.default_rng(args.seed))
        result = dict(manifold=manifold(exact, coefficients))
        if not args.skip_random:
            result["random"] = random_covariances(exact, lags, coefficients, args.seed)
        result["suite"] = suite(exact, lags, args.seed, args.max_frames)
        result["bench"] = hashlib.sha256(
            b"".join(
                (Path(__file__).parent / f).read_bytes()
                for f in ("model.py", "scenarios.py", "metrics.py", "capon.py")
            )
        ).hexdigest()
        Path(args.output).write_text(
            json.dumps(result, indent=2, allow_nan=False) + "\n"
        )
    finally:
        exact.close()
        lags.close()


if __name__ == "__main__":
    main()
