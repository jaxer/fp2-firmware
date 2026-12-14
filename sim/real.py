"""Measured idle-room statistics and linear IQ16 superposition; no device I/O.

The calibration is conditional on one room/frame. RCS remains on the original
simulator's assumed link budget, not an absolute device sensitivity measurement.
"""

import argparse
from dataclasses import replace
import hashlib
import json
from pathlib import Path
import struct
import numpy as np
from .model import Effects, Simulator, Waveform
from .native import Native
from .recording import Recording, capture_native_options, capture_flags_for_native


def complex_cube(iq):
    return iq[..., 1].astype(float) + 1j * iq[..., 0]


def iq16(z):
    values = np.rint(np.stack((z.imag, z.real), axis=-1))
    clipped = int(np.count_nonzero((values < -32768) | (values > 32767)))
    return np.clip(values, -32768, 32767).astype("<i2"), clipped


def range_response(native, sim, scatterers, time=0.0, walls=()):
    # Normalize a target-only voltage before the native integer FFT, then scale
    # its result back. This preserves fractional ADC amplitudes for weak target
    # superposition; quantizing a weak target alone would erase it below 0.5 LSB.
    # 500 ADC counts gives <8k FFT counts for a bin-centred Hann-windowed tone.
    voltage = sim.voltage(scatterers, time, walls, noise=False, leakage=False)
    peak = float(np.max(abs(voltage)))
    if not peak:
        return np.zeros((212, 72, 12), complex)
    gain = 500 / peak
    adc, clipped = iq16(voltage * gain)
    if clipped:
        raise ValueError("target normalization clipped")
    return complex_cube(native.range(adc)) / gain


def digest(recording):
    return hashlib.sha256(
        b"".join(
            (recording.path / name).read_bytes()
            for name in (
                "capture-header.bin",
                "frames.npy",
                "history.npy",
                "conditioned.npy",
            )
        )
    ).hexdigest()


def statistics(z, history=None):
    mean = z.mean(axis=1)
    residual = z - mean[:, None]
    power = np.mean(abs(residual) ** 2, axis=1)
    # Within-frame common gain variation of the strongest coherent near field.
    anchor = mean[:20]
    gain = np.einsum("rla,ra->l", z[:20], anchor.conj()) / np.sum(abs(anchor) ** 2)
    reduced = z - mean[:, None] * gain[None, :, None]
    noise = np.mean(abs(reduced) ** 2, axis=1) * 72 / 71
    norm = residual / np.sqrt(np.maximum(power[:, None], 1e-12))
    psd = np.mean(abs(np.fft.fft(norm, axis=1)) ** 2 / 72, axis=(0, 2))
    norm_far = norm[20:]
    corr = np.einsum("rla,rlb->ab", norm_far, norm_far.conj()) / (192 * 72)
    lag1 = np.mean(norm_far[:, 1:] * norm_far[:, :-1].conj())
    radial_corr = np.mean(norm_far[1:] * norm_far[:-1].conj())
    normalized = (abs(residual[20:]) ** 2 / np.maximum(power[20:, None], 1e-12)).ravel()
    coherent = np.mean(abs(mean) ** 2, axis=1)
    out = dict(
        range_bin_m=Waveform.firmware().range_bin,
        noise_power_by_range=np.mean(noise, axis=1).tolist(),
        residual_power_by_range=power.mean(axis=1).tolist(),
        coherent_power_by_range=coherent.tolist(),
        residual_power_by_antenna=power.mean(axis=0).tolist(),
        residual_power_by_chirp=np.mean(abs(residual) ** 2, axis=(0, 2)).tolist(),
        normalized_noise_power_quantiles=np.quantile(
            normalized, [0.1, 0.5, 0.9, 0.99]
        ).tolist(),
        gaussian_complex_power_expected_quantiles=(
            -np.log(1 - np.array([0.1, 0.5, 0.9, 0.99]))
        ).tolist(),
        near_coherent_fraction=float(coherent[:6].sum() / coherent.sum()),
        coherent_to_residual_power=float(np.sum(abs(mean) ** 2) / np.sum(power)),
        channel_bin0_mean_im_re=np.stack((mean[0].imag, mean[0].real), -1).tolist(),
        far_channel_coherence_max=float(np.max(abs(corr - np.diag(np.diag(corr))))),
        far_chirp_lag1_im_re=[float(lag1.imag), float(lag1.real)],
        adjacent_range_correlation_im_re=[
            float(radial_corr.imag),
            float(radial_corr.real),
        ],
        normalized_slow_time_psd=psd.tolist(),
        slow_time_spur_peak_to_median=float(max(psd[1:]) / np.median(psd[1:])),
        common_gain_amplitude_sd=float(gain.real.std(ddof=1)),
        common_gain_phase_sd_rad=float(gain.imag.std(ddof=1)),
        clipping_samples=int(
            np.count_nonzero(
                (z.real == -32768)
                | (z.real == 32767)
                | (z.imag == -32768)
                | (z.imag == 32767)
            )
        ),
    )
    if history is not None:
        # Stored history is in gather-swapped lane order: raw real is lane 0.
        h = history[..., 0].astype(float) + 1j * history[..., 1]
        out.update(
            history_mean_rms_error=float(np.sqrt(np.mean(abs(h.mean(2) - mean) ** 2))),
            history_slot_variance=float(np.mean(np.var(h, axis=2, ddof=1))),
        )
    return out, mean, noise, gain


class IdleProfile:
    def __init__(self, path, native):
        self.recording = Recording(path)
        if self.recording.meta["version"] != 2:
            raise ValueError("idle profile requires a v2 pre-frame snapshot")
        if native.record != self.recording.record:
            raise ValueError("native/model must use the recording calibration")
        self.z = complex_cube(self.recording.frames[0])
        self.stats, self.mean, self.noise_power, gain = statistics(
            self.z, self.recording.history
        )
        # White reference goes through exactly the firmware window/integer FFT.
        probe = Simulator(
            native,
            91834,
            Effects(
                noise_rms=16,
                leakage=0,
                phase_noise_rad=0,
                channel_gain_std=0,
                channel_phase_std=0,
                multipath=False,
            ),
        )
        white = complex_cube(native.range(probe.adc([])))
        variance = np.mean(np.var(white[20:], axis=1, ddof=1))
        self.noise_rms = float(16 * np.sqrt(np.mean(self.noise_power[20:]) / variance))
        reduced = self.z - self.mean[:, None] * gain[None, :, None]
        unit = reduced[20:] / np.sqrt(self.noise_power[20:, None])
        correlation = np.einsum("rla,rlb->ab", unit, unit.conj()) / (192 * 71)
        # One global spatial correlation avoids fitting 212 noisy 12x12 matrices.
        # Small diagonal shrinkage makes the fitted transform well-conditioned.
        correlation = 0.99 * correlation + 0.01 * np.eye(12)
        self.noise_cholesky = np.linalg.cholesky(correlation)
        real_adjacent = np.mean(unit[1:] * unit[:-1].conj())
        white_unit = (white - white.mean(1)[:, None]) / np.sqrt(
            np.maximum(np.var(white, axis=1)[:, None], 1e-12)
        )
        white_adjacent = np.mean(white_unit[21:] * white_unit[20:-1].conj())
        self.range_phase_step = float(np.angle(real_adjacent / white_adjacent))
        self.gain_covariance = np.cov(np.stack((gain.real, gain.imag)), ddof=1)
        self.source = digest(self.recording)

    def metadata(self):
        return dict(
            version=1,
            source_sha256=self.source,
            source=str(self.recording.path),
            frame=self.recording.numbers[0],
            noise_rms_adc=self.noise_rms,
            target_reference_adc_snr_db=0.0,
            leakage_model="Measured complex coherent template, including bins 0..211; leakage and room reflections inseparable",
            noise_model="Per-range/channel residual power, global 12-channel complex correlation, adjacent-range phase; native ADC/FFT white source",
            adjacent_range_phase_step_rad=self.range_phase_step,
            temporal_model="IID within-frame common gain fitted to 72 chirps; no measured long-time noise process",
            stats=self.stats,
        )


class CalibratedSimulator:
    """New synthetic noise over measured coherent clutter, with a declared link scale."""

    def __init__(self, native, profile, seed=6843, effects=None):
        self.native, self.profile = native, profile
        effects = replace(
            effects or Effects(),
            noise_rms=profile.noise_rms,
            leakage=0,
            phase_noise_rad=0,
            channel_gain_std=0,
            channel_phase_std=0,
        )
        self.sim = Simulator(native, seed, effects)
        self.w = self.sim.w
        probe = Simulator(native, 91835, replace(effects, multipath=False))
        samples = np.stack(
            [complex_cube(native.range(probe.adc([]))) for _ in range(4)]
        )
        expected = np.mean(np.var(samples, axis=2, ddof=1), axis=0)
        self.unit_scale = 1 / np.sqrt(np.maximum(expected, 1e-12))
        self.bias = samples.mean(axis=(0, 2))
        self.rng = np.random.default_rng(seed + 81000)
        self.clipped = 0

    def cube(self, scatterers, time=0.0, walls=(), *, components=False):
        """Optionally return the exact pre-quantization terms for host diagnosis.

        The default result and RNG progression are unchanged. Components are
        synthetic model terms, never replacement data for a recorded device.
        """
        noise = complex_cube(
            self.native.range(self.sim.adc([], time, noise=True, leakage=False))
        )
        noise = (noise - self.bias[:, None]) * self.unit_scale[:, None]
        noise = (noise.reshape(-1, 12) @ self.profile.noise_cholesky.T).reshape(
            noise.shape
        )
        color = np.sqrt(self.profile.noise_power) * np.exp(
            1j * np.arange(212)[:, None] * self.profile.range_phase_step
        )
        noise *= color[:, None]
        target = range_response(self.native, self.sim, scatterers, time, walls)
        gain = self.rng.multivariate_normal(
            [0, 0], self.profile.gain_covariance, size=72
        )
        background = (
            self.profile.mean[:, None]
            * (1 + gain[:, 0] + 1j * gain[:, 1])[None, :, None]
        )
        result, clipped = iq16(background + noise + target)
        self.clipped += clipped
        if components:
            return result, dict(background=background, noise=noise, target=target)
        return result


class RecordedScene:
    """Actual unchanged IQ background plus native-FFT simulated target voltage.

    Each trial restores the saved real history. Add target means for the preceding
    eight frames in physical slot order. Past raw cubes were not captured, so
    floor(real_mean)+floor(target_mean) has at most one LSB mean error against
    floor(real_mean+target_mean), absent saturation. No repeated-noise history is
    invented or accumulated. This is a conditional snapshot, not a time series.
    """

    def __init__(self, native, profile, reference_snr_db=0.0):
        self.native, self.profile = native, profile
        self.recording = profile.recording
        self.sim = Simulator(
            native,
            0,
            Effects(
                snr_db=reference_snr_db,
                noise_rms=profile.noise_rms,
                leakage=0,
                phase_noise_rad=0,
                channel_gain_std=0,
                channel_phase_std=0,
                multipath=False,
            ),
        )
        self.clipped = 0

    def response(self, scatterers, time=0.0):
        return range_response(self.native, self.sim, scatterers, time)

    def mix(self, trajectory, time=0.0):
        r = self.recording
        h = r.meta["capture"]
        # Keep the no-target replay byte-identical (including history rounding).
        target = self.response(trajectory(time), time)
        # Define digital superposition as rounding the target delta once,
        # then adding to the already quantized real FFT cube (no tie-parity
        # ambiguity). History uses the same quantized target deltas.
        delta, clipped = iq16(target)
        self.clipped += clipped
        mixed = r.frames[0].astype(np.int32) + delta.astype(np.int32)
        self.clipped += int(np.count_nonzero((mixed < -32768) | (mixed > 32767)))
        cube = np.clip(mixed, -32768, 32767).astype("<i2")
        history = r.history.astype(np.int32).copy()
        for age in range(8):
            previous = time - (8 - age) * self.sim.w.frame_s
            past = self.response(trajectory(previous), previous)
            # Native clutter_commit: first 64 loops, arithmetic >>6, then swap.
            quantized, clipped = iq16(past)
            self.clipped += clipped
            mean = np.sum(quantized[:, :64].astype(np.int64), axis=1) // 64
            slot = (h["oldest"] + age) % 8
            history[:, :, slot] += mean[..., ::-1].astype(np.int32)
        self.clipped += int(np.count_nonzero((history < -32768) | (history > 32767)))
        history = np.clip(history, -32768, 32767).astype("<i2")
        return cube, history

    def evaluate(self, trajectory, time=0.0):
        r = self.recording
        h = r.meta["capture"]
        cube, history = self.mix(trajectory, time)
        self.native.restore_dss(
            history,
            r.conditioned,
            bytes.fromhex(h["geometry_hex"] + h["active_calibration_hex"]),
            h["oldest"],
        )
        points, message = self.native.replay_dss(
            cube, r.numbers[0], h["mode"], h["point_base"]
        )
        _, _, dynamic, static, _ = struct.unpack_from("<5I", message)
        return points[: dynamic + static], (dynamic, static), message


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording")
    parser.add_argument("--output", required=True)
    parser.add_argument("--inject", choices=("walking", "breathing"))
    parser.add_argument("--range", type=float, default=3.0)
    parser.add_argument("--rcs", type=float, default=0.01)
    parser.add_argument("--phase", type=float, default=0.0)
    parser.add_argument("--breath-phase", type=float, default=0.0)
    parser.add_argument("--azimuth", type=float, default=0.0, help="radians")
    parser.add_argument("--reference-snr-db", type=float, default=0.0)
    parser.add_argument("--kernel", choices=("exact", "lags"), default="lags")
    args = parser.parse_args()
    r = Recording(args.recording)
    # Profiling replays the saved path; injected exports deliberately test the
    # current product preset and identify it independently of the source frame.
    flags = (
        (12 | (2 if args.kernel == "lags" else 0))
        if args.inject
        else r.meta["capture"]["flags"]
    )
    native = Native(r.record, **capture_native_options(dict(flags=flags)))
    try:
        profile = IdleProfile(args.recording, native)
        if args.inject:
            if args.range < 0.6 or args.rcs < 0:
                parser.error("injection range must be >=0.6 m and RCS nonnegative")
            from .real_sensitivity import trajectory
            from tools.bench.radar_capture_extract import export_record, decode_header
            import zlib

            scene = RecordedScene(native, profile, args.reference_snr_db)
            at = trajectory(
                args.inject,
                args.range,
                args.azimuth,
                args.rcs,
                args.phase,
                args.breath_phase,
            )
            cube, history = scene.mix(at)
            h = r.meta["capture"]
            native.restore_dss(
                history,
                r.conditioned,
                bytes.fromhex(h["geometry_hex"] + h["active_calibration_hex"]),
                h["oldest"],
            )
            points, message = native.replay_dss(
                cube, r.numbers[0], h["mode"], h["point_base"]
            )
            dynamic, static = struct.unpack_from("<2I", message, 8)
            raw = bytearray((r.path / "capture-header.bin").read_bytes())
            struct.pack_into("<2I", raw, 72, dynamic, static)
            struct.pack_into(
                "<I",
                raw,
                92,
                capture_flags_for_native(native, phase_record=bool(h["flags"] & 1)),
            )
            raw[220:356] = message
            payload = (
                cube.tobytes()
                + history.tobytes()
                + r.conditioned.tobytes()
                + points.tobytes()
            )
            struct.pack_into("<2I", raw, 16, zlib.crc32(payload), 0)
            struct.pack_into("<I", raw, 20, zlib.crc32(raw))
            provenance = dict(
                source="Real idle background plus simulated target; not a new device capture",
                source_sha256=profile.source,
                reference_points="host-generated mixture",
                target=dict(
                    kind=args.inject,
                    range_m=args.range,
                    equivalent_rcs_m2=args.rcs,
                    phase=args.phase,
                    breath_phase=args.breath_phase,
                    azimuth=args.azimuth,
                ),
                reference_adc_snr_db=args.reference_snr_db,
                history="Saved real pre-frame means plus target means; <=1 LSB ambiguity",
                clipping_samples=scene.clipped,
            )
            export_record(
                Path(args.output), decode_header(raw), raw, payload, provenance
            )
            print(json.dumps(provenance, indent=2))
            return
        old = Simulator(native, 6843)
        from .scenarios import SCENARIOS

        patches, _ = SCENARIOS[0].scene(10.0)
        old_stats, *_ = statistics(
            complex_cube(native.range(old.adc(patches, walls=((0, -3.0), (2, -1.0)))))
        )
        calibrated = CalibratedSimulator(native, profile)
        new_stats, *_ = statistics(complex_cube(calibrated.cube([])))
        report = profile.metadata()
        report.update(previous_empty_model=old_stats, calibrated_empty_model=new_stats)
        Path(args.output).write_text(
            json.dumps(report, indent=2, allow_nan=False) + "\n"
        )
        print(
            json.dumps(
                {
                    k: v
                    for k, v in report.items()
                    if k
                    not in ("stats", "previous_empty_model", "calibrated_empty_model")
                },
                indent=2,
            )
        )
    finally:
        native.close()


if __name__ == "__main__":
    main()
