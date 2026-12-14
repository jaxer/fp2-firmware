"""Seeded narrowband far-field FMCW scene model; metres, seconds, square metres."""

from dataclasses import dataclass, asdict
import re
import numpy as np
from .native import FW

C = 299792458.0


@dataclass(frozen=True)
class Waveform:
    carrier_hz: float
    slope_hz_s: float
    sample_rate_hz: float
    idle_s: float
    ramp_s: float
    adc_start_s: float
    frame_s: float
    samples: int = 256
    loops: int = 72
    tx_order: tuple = (1, 2, 4)

    @classmethod
    def firmware(cls):
        source = (FW / "mss_rf.c").read_text()
        profile = source.split("static const uint8_t profile[] = {")[1].split("};")[0]
        fields = [
            int(x, 0)
            for x in re.findall(r"LE(?:16|32)\((0x[0-9a-f]+|[0-9]+)\)", profile)
        ]
        # Profile fixed-point fields: TI 60 GHz link units.
        _, _, start, idle, adc, ramp, _, _, slope, _, samples, rate, *_ = fields
        header = (FW / "mss_rf.h").read_text()
        ms = int(re.search(r"FP2_MSS_NORMAL_FRAME_MS\s*=\s*(\d+)", header)[1])
        tx = tuple(int(v) for v in re.findall(r"CHIRP\(\d, (\d)\)", source))
        if samples != 256 or tx != (1, 2, 4) or "LE16(72)" not in source:
            raise ValueError("unsupported firmware acquisition dimensions")
        return cls(
            start * 2.7e9 / 2**26,
            slope * 2.7e9 * 900 / 2**26 * 1e6,
            rate * 1000.0,
            idle * 1e-8,
            ramp * 1e-8,
            adc * 1e-8,
            ms / 1000.0,
            tx_order=tx,
        )

    @property
    def wavelength(self):
        return C / self.carrier_hz

    @property
    def range_bin(self):
        return C * self.sample_rate_hz / (2 * self.slope_hz_s * self.samples)

    @property
    def velocity_bin(self):
        return self.wavelength / (2 * 64 * 3 * (self.idle_s + self.ramp_s))

    def metadata(self):
        return asdict(self)


@dataclass
class Scatterer:
    position: np.ndarray
    velocity: np.ndarray
    rcs: float = 1.0
    phase: float = 0.0
    direct_amplitude: float = 1.0


@dataclass
class TrajectoryScatterer:
    """Host-only patch sampled at absolute physical chirp times.

    ``sample(times)`` returns position/velocity arrays ``times.shape + (3,)``
    and an RCS array ``times.shape``. The original constant-velocity Scatterer
    renderer is left unchanged for existing scenes and capture regressions.
    """

    sample: object
    phase: float = 0.0


@dataclass
class Effects:
    # SNR of 1 m² at 3 m in one complex ADC sample; not detector output SNR.
    snr_db: float = 0.0
    noise_rms: float = 16.0
    phase_noise_rad: float = 0.002
    leakage: float = 20.0
    channel_gain_std: float = 0.02
    channel_phase_std: float = 0.02
    multipath: bool = True
    reflection: float = 0.35


class Simulator:
    def __init__(self, native, seed=1, effects=None, waveform=None):
        self.w = waveform or Waveform.firmware()
        self.effects = effects or Effects()
        self.rng = np.random.default_rng(seed)
        self.az, self.el = native.az, native.el
        self.channel = (
            1 + self.rng.normal(0, self.effects.channel_gain_std, 12)
        ) * np.exp(1j * self.rng.normal(0, self.effects.channel_phase_std, 12))
        record = np.frombuffer(native.record[:96], "<f4").reshape(12, 2)
        self.calibration = record[:, 1] + 1j * record[:, 0]
        self.fast = np.arange(256) / self.w.sample_rate_hz
        self.slow = (np.arange(72)[:, None] * 3 + np.arange(12)[None, :] // 4) * (
            self.w.idle_s + self.w.ramp_s
        ) + self.w.adc_start_s

    def voltage(self, scatterers, time=0.0, walls=(), *, noise=True, leakage=True):
        e, w = self.effects, self.w
        signal = np.zeros((72, 12, 256), complex)
        paths = []
        trajectories = []
        for s in scatterers:
            if isinstance(s, TrajectoryScatterer):
                trajectories.append(s)
                continue
            paths.append((s, s, s.direct_amplitude))
            if e.multipath:
                for axis, offset in walls:
                    p, v = s.position.copy(), s.velocity.copy()
                    p[axis] = 2 * offset - p[axis]
                    v[axis] *= -1
                    image = Scatterer(p, v, s.rcs, s.phase)
                    # Exactly one reflected leg: TX->wall->target->RX and reciprocal.
                    paths.extend(((image, s, e.reflection), (s, image, e.reflection)))
        rxaz = np.tile(self.az[:4] - self.az[0], 3)
        rxel = np.tile(self.el[:4] - self.el[0], 3)
        txaz, txel = self.az - rxaz, self.el - rxel
        for tx, rx, reflection in paths:
            rt, rr = np.linalg.norm(tx.position), np.linalg.norm(rx.position)
            if min(rt, rr) < 0.1 or tx.rcs <= 0:
                continue
            ut, ur = tx.position / rt, rx.position / rr
            distance = rt + rr
            fd = (tx.velocity @ ut + rx.velocity @ ur) / w.wavelength
            beat = w.slope_hz_s * distance / C + fd
            # Gather in dss_cube swaps halfwords, equivalent to i*conj(z).
            # Thus ADC uses conjugate steering; firmware sees its own table sign.
            spatial = np.pi * (
                txaz * ut[0] + txel * ut[2] + rxaz * ur[0] + rxel * ur[2]
            )
            phase = (
                -2 * np.pi * distance / w.wavelength
                + tx.phase
                + spatial[None, :]
                + -2 * np.pi * fd * self.slow
            )
            amplitude = (
                e.noise_rms
                * 10 ** (e.snr_db / 20)
                * np.sqrt(tx.rcs)
                * 9
                / (rt * rr)
                * reflection
            )
            signal += (
                amplitude
                * np.exp(1j * phase)[..., None]
                * np.exp(-2j * np.pi * beat * self.fast)
            )
        for patch in trajectories:
            position, velocity, rcs = patch.sample(time + self.slow)
            position, velocity, rcs = map(np.asarray, (position, velocity, rcs))
            if (
                position.shape != self.slow.shape + (3,)
                or velocity.shape != position.shape
                or rcs.shape != self.slow.shape
            ):
                raise ValueError("trajectory must sample every physical chirp/channel")
            samples = [(position, velocity, position, velocity, 1.0, False)]
            if e.multipath:
                for axis, offset in walls:
                    image, derivative = position.copy(), velocity.copy()
                    image[..., axis] = 2 * offset - image[..., axis]
                    derivative[..., axis] *= -1
                    # Reciprocal one-wall legs have the same path length and
                    # Doppler; sum their different array phases before fast time.
                    samples.append(
                        (image, derivative, position, velocity, e.reflection, True)
                    )
            for tx, tv, rx, rv, reflection, reciprocal in samples:
                rt, rr = np.linalg.norm(tx, axis=-1), np.linalg.norm(rx, axis=-1)
                if np.any(rt < 0.1) or np.any(rr < 0.1) or np.any(rcs < 0):
                    raise ValueError("invalid moving-patch range/RCS")
                ut, ur = tx / rt[..., None], rx / rr[..., None]
                distance = rt + rr
                fd = (
                    np.sum(tv * ut, axis=-1) + np.sum(rv * ur, axis=-1)
                ) / w.wavelength
                beat = w.slope_hz_s * distance / C + fd
                spatial = np.pi * (
                    txaz * ut[..., 0]
                    + txel * ut[..., 2]
                    + rxaz * ur[..., 0]
                    + rxel * ur[..., 2]
                )
                # Exact slow-time geometry already includes carrier Doppler.
                # Adding -2*pi*fd*slow here would count the motion twice.
                phase = -2 * np.pi * distance / w.wavelength + patch.phase + spatial
                amplitude = (
                    e.noise_rms
                    * 10 ** (e.snr_db / 20)
                    * np.sqrt(rcs)
                    * 9
                    / (rt * rr)
                    * reflection
                )
                coefficient = amplitude * np.exp(1j * phase)
                if reciprocal:
                    other_spatial = np.pi * (
                        txaz * ur[..., 0]
                        + txel * ur[..., 2]
                        + rxaz * ut[..., 0]
                        + rxel * ut[..., 2]
                    )
                    coefficient += amplitude * np.exp(
                        1j
                        * (
                            -2 * np.pi * distance / w.wavelength
                            + patch.phase
                            + other_spatial
                        )
                    )
                # Uniform fast-time samples need one complex exponential per
                # chirp, followed by multiplication; keep curved slow time exact.
                tone = np.empty(self.slow.shape + (w.samples,), complex)
                tone[..., 0] = 1.0
                tone[..., 1:] = np.exp(-2j * np.pi * beat / w.sample_rate_hz)[..., None]
                np.multiply.accumulate(tone, axis=-1, out=tone)
                signal += coefficient[..., None] * tone
        if leakage:
            signal += e.leakage
        signal *= self.channel[None, :, None] * np.conj(self.calibration)[None, :, None]
        signal *= np.exp(1j * self.rng.normal(0, e.phase_noise_rad, (72, 1, 256)))
        if noise:
            signal += (
                e.noise_rms
                / np.sqrt(2)
                * (
                    self.rng.normal(size=signal.shape)
                    + 1j * self.rng.normal(size=signal.shape)
                )
            )
        return signal

    def adc(self, scatterers, time=0.0, walls=(), *, noise=True, leakage=True):
        signal = self.voltage(scatterers, time, walls, noise=noise, leakage=leakage)
        # Complex input is imag16, real16, exactly as Fp2DssIq16 in ADC memory.
        return np.clip(
            np.rint(np.stack((signal.imag, signal.real), -1)), -32768, 32767
        ).astype("<i2")
