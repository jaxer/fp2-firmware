"""Independent analytic physics checks and measured firmware limitations."""

import ctypes as Ctypes
import re
import math
import numpy as np
from .native import FW
from .model import Effects, Simulator, Scatterer


def validate(native):
    e = Effects(
        snr_db=20,
        noise_rms=16,
        leakage=0,
        phase_noise_rad=0,
        channel_gain_std=0,
        channel_phase_std=0,
        multipath=False,
    )
    sim = Simulator(native, seed=7, effects=e)
    w = sim.w
    rbin = 60
    position = np.array([0.0, rbin * w.range_bin, 0.0])
    velocity = np.array([0.0, 3 * w.velocity_bin, 0.0])
    adc = sim.adc([Scatterer(position, velocity)])
    cube = native.range(adc)
    z = cube[..., 1].astype(float) + 1j * cube[..., 0]
    peak = int(np.argmax(np.mean(abs(z) ** 2, axis=(1, 2))))
    # Independent numpy range FFT: native FFT has positive sign and fixed-point scaling.
    raw = adc[..., 1].astype(float) + 1j * adc[..., 0]
    reference = np.fft.ifft(raw * np.hanning(256), axis=-1) * 256
    reference_peak = int(np.argmax(np.mean(abs(reference) ** 2, axis=(0, 1))))
    # A bin-centred target under Hann: coherent gain / noise gain = sum(w)^2/sum(w²).
    off = np.r_[10:40, 85:130]
    measured_snr = float(
        10 * np.log10(np.mean(abs(z[rbin]) ** 2) / np.mean(abs(z[off]) ** 2))
    )
    expected_snr = (
        e.snr_db
        + 40 * np.log10(3 / np.linalg.norm(position))
        + 10 * np.log10(np.sum(np.hanning(256)) ** 2 / np.sum(np.hanning(256) ** 2))
    )
    points, _, _ = native.frame(cube, 0)
    near = points[abs(points[:, 0] - np.linalg.norm(position)) < w.range_bin * 1.5]
    hit = near[np.argmax(near[:, 4])] if len(near) else np.full(5, np.nan)
    # TDM timing intentionally retained; the factory firmware does not fully compensate motion angle bias.
    point_check = dict(
        range_bin=peak,
        expected_range_bin=rbin,
        numpy_peak=reference_peak,
        velocity_m_s=float(hit[3]),
        expected_velocity_m_s=float(velocity[1]),
        azimuth_rad=float(hit[1]),
        elevation_rad=float(hit[2]),
        adc_snr_db=e.snr_db,
        range_snr_db=measured_snr,
        expected_range_snr_db=float(expected_snr),
    )

    off_axis = []
    for azimuth, elevation in ((0.3, 0.1), (-0.3, -0.1)):
        native.reset()
        p = 3 * np.array(
            [
                np.sin(azimuth) * np.cos(elevation),
                np.cos(azimuth) * np.cos(elevation),
                np.sin(elevation),
            ]
        )
        pts, _, _ = native.frame(native.range(sim.adc([Scatterer(p, p / 3 * 0.5)])), 0)
        candidates = pts[abs(pts[:, 0] - 3) < 0.1]
        strongest = candidates[np.argmax(candidates[:, 4])]
        off_axis.append(
            dict(
                expected_azimuth=azimuth,
                expected_elevation=elevation,
                measured_azimuth=float(strongest[1]),
                measured_elevation=float(strongest[2]),
            )
        )
    off_axis_ok = all(
        abs(x["expected_azimuth"] - x["measured_azimuth"]) < 0.06
        and abs(x["expected_elevation"] - x["measured_elevation"]) < 0.05
        for x in off_axis
    )
    velocity_step = float.fromhex(
        re.search(
            r"\.velocity_step = (0x[\da-f.p+-]+)f", (FW / "dss_frame.c").read_text()
        )[1]
    )
    point_check["doppler_bin"] = round(float(hit[3]) / velocity_step)
    point_check["expected_doppler_bin"] = 3

    # Closed-form loaded rank-one covariance, compared with production Capon kernel.
    source = (FW / "dss_steering.c").read_text()

    def grid(name):
        return float.fromhex(
            re.search(r"\." + name + r" = (-?0x[\da-f.p+-]+)f", source)[1]
        )

    u = grid("azimuth_origin") + np.arange(203) * grid("azimuth_step")
    steering = np.exp(-1j * np.pi * u[:, None] * native.az)
    a = np.ones(12, complex)
    power, noise = 20.0, 1.0
    covariance = noise * np.eye(12) + power * np.outer(a, a.conj())
    alpha = noise + 0.01 * (noise + power)
    expected = 1 / (
        12 / alpha
        - power * abs(steering.conj() @ a) ** 2 / (alpha * (alpha + 12 * power))
    )
    packed = np.stack((covariance.imag, covariance.real), -1).astype(np.float32)
    spectrum = np.empty(203, np.float32)
    native.lib.sim_capon.argtypes = [Ctypes.c_void_p, Ctypes.c_void_p, Ctypes.c_void_p]
    if native.lib.sim_capon(native.handle, packed.ctypes.data, spectrum.ctypes.data):
        raise RuntimeError("Capon inversion failed")

    def width(s):
        bins = np.flatnonzero(s >= max(s) / 2)
        return float(u[bins[-1]] - u[bins[0]])

    relative = float(np.max(abs(spectrum - expected) / expected))
    capon = dict(
        relative_max_error=relative,
        expected_fwhm_direction_cosine=width(expected),
        measured_fwhm_direction_cosine=width(spectrum),
    )

    # Hann range resolution is ~2 bins (first null), not one unwindowed FFT bin.
    two = [
        Scatterer(
            np.array([0.0, (60 + j * 2) * w.range_bin, 0.0]),
            np.array([0.0, (-1 if j else 1) * w.velocity_bin * 4, 0.0]),
            0.5,
            j * 1.3,
        )
        for j in range(2)
    ]
    twin = native.range(sim.adc(two))
    power_range = np.mean(np.sum(twin.astype(float) ** 2, -1), axis=(1, 2))
    peaks = [
        i
        for i in range(58, 65)
        if power_range[i] > power_range[i - 1] and power_range[i] > power_range[i + 1]
    ]
    two_target = dict(
        separation_m=2 * w.range_bin, expected_bins=[60, 62], measured_peaks=peaks
    )

    # SO-CFAR on independent exponential power cells, range threshold alpha=5,
    # with independent adjacent-angle peak gate. L is the Laplace transform
    # of min(two independent Gamma(n, rate=n) training means).
    def laplace(s):
        n = 8
        return 2 * sum(
            math.factorial(n + k - 1)
            / (math.factorial(n - 1) * math.factorial(k))
            * n ** (n + k)
            / (s + 2 * n) ** (n + k)
            for k in range(n)
        )

    pfa = laplace(5) - laplace(10) + laplace(15) / 3
    native.lib.sim_cfar_null.argtypes = [Ctypes.c_void_p, Ctypes.POINTER(Ctypes.c_uint)]
    native.lib.sim_cfar_null.restype = Ctypes.c_uint
    rng = np.random.default_rng(42)
    observed = 0
    maps = 256
    for _ in range(maps):
        heatmap = rng.exponential(size=(203, 212)).astype(np.float32)
        count = Ctypes.c_uint()
        native.lib.sim_cfar_null(heatmap.ctypes.data, Ctypes.byref(count))
        observed += count.value
    cells = maps * 199 * 156
    measured_pfa = observed / cells
    cfar_check = dict(
        designed_pfa=pfa,
        measured_pfa=measured_pfa,
        cells=cells,
        relative_error=abs(measured_pfa / pfa - 1),
        scope="Production SO-CFAR in homogeneous range+peak configuration, independent exponential cells; not the full normal-frame detector.",
    )

    # End-to-end noise-only null, using exactly the current firmware CFAR, including far bins.
    native.reset()
    noise_sim = Simulator(
        native,
        seed=12,
        effects=Effects(
            snr_db=0,
            leakage=0,
            phase_noise_rad=0,
            channel_gain_std=0,
            channel_phase_std=0,
            multipath=False,
        ),
    )
    counts, near_counts, far_counts = [], [], []
    for i in range(64):
        pts, _, _ = native.frame(native.range(noise_sim.adc([])), i)
        counts.append(len(pts))
        near_counts.append(int(np.sum(pts[:, 0] < 180 * w.range_bin)))
        far_counts.append(len(pts) - near_counts[-1])
    null = dict(
        frames=64,
        false_points_per_frame=float(np.mean(counts)),
        below_bin_180=float(np.mean(near_counts)),
        far_bins=float(np.mean(far_counts)),
        designed_pfa=None,
        pfa_certified=False,
        reason="Normal processing uses SO-CFAR, angle OR peak gates and correlated Capon cells; no nominal Pfa is configured. A CA-CFAR exponential-cell formula would not certify this detector.",
    )
    passed = (
        off_axis_ok
        and point_check["doppler_bin"] == 3
        and peak == rbin == reference_peak
        and abs(measured_snr - expected_snr) < 3
        and abs(hit[3] - velocity[1]) < w.velocity_bin * 0.6
        and abs(hit[1]) < 0.06
        and abs(hit[2]) < 0.04
        and cfar_check["relative_error"] < 0.05
        and relative < 0.03
        and abs(width(spectrum) - width(expected)) < 0.02
        and peaks == [60, 62]
    )
    return dict(
        passed=bool(passed),
        waveform=w.metadata(),
        point=point_check,
        off_axis=off_axis,
        capon=capon,
        two_target=two_target,
        homogeneous_cfar=cfar_check,
        noise_only=null,
        real_capture_comparison=dict(
            available=False,
            reason="Analytic validate has no recording input. Real idle statistics and exact replay are separate: sim.real and sim replay; see sim/REAL-IDLE.md.",
        ),
        certification="Analytic model checks only; Pfa and real-room quality remain unverified.",
    )
