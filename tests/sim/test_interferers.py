"""Physical kinematics/phase checks for declared synthetic interferers."""

import unittest
import numpy as np
from sim.model import Simulator, Effects, Scatterer, TrajectoryScatterer, Waveform
from sim.interferers import interferers


class DummyNative:
    az = np.array([0, 1, 2, 3, 2, 3, 4, 5, 4, 5, 6, 7])
    el = np.zeros(12)
    record = np.tile(np.array([0, 1], dtype="<f4"), 12).tobytes()


class InterfererTests(unittest.TestCase):
    def test_rotor_fixed_centroid_derivative_and_blade_flashes(self):
        patches = interferers("fan_only", seed=6843)
        times = np.linspace(0, 1, 2001)
        samples = [p.sample(times) for p in patches]
        positions = np.stack([s[0] for s in samples])
        np.testing.assert_allclose(
            positions.mean(0),
            np.broadcast_to([1.5, 4.0, 0.35], (len(times), 3)),
            atol=2e-15,
        )
        for patch, (position, velocity, rcs) in zip(patches, samples):
            h = 1e-6
            derivative = (patch.sample(times + h)[0] - patch.sample(times - h)[0]) / (
                2 * h
            )
            np.testing.assert_allclose(derivative, velocity, atol=1e-8)
            self.assertGreater(float(rcs.max() / rcs.min()), 25)
        # A threefold rotor's coherent echo repeats after one blade interval.
        sim = Simulator(
            DummyNative(),
            effects=Effects(
                noise_rms=16,
                leakage=0,
                phase_noise_rad=0,
                channel_gain_std=0,
                channel_phase_std=0,
                multipath=False,
            ),
        )
        period = 1 / (3 * patches[0].sample.frequency)
        a = sim.voltage(patches, 0.032, noise=False, leakage=False)
        b = sim.voltage(patches, 0.032 + period, noise=False, leakage=False)
        np.testing.assert_allclose(a, b, atol=2e-10)

    def test_curved_burst_cannot_be_a_frozen_velocity_tone(self):
        patch = interferers("fan_only", seed=6843)[1].sample
        times = np.array(
            [0.0, 72 * 3 * (Waveform.firmware().idle_s + Waveform.firmware().ramp_s)]
        )
        position, velocity, _ = patch(times)
        linear = position[0] + velocity[0] * times[1]
        self.assertGreater(float(np.linalg.norm(position[1] - linear)), 0.02)

    def test_curtain_is_extended_and_velocity_is_consistent(self):
        patches = interferers("curtain_only", seed=94683)
        times = np.linspace(0, 20, 401)
        positions = []
        for patch in patches:
            p, v, rcs = patch.sample(times)
            h = 1e-5
            derivative = (patch.sample(times + h)[0] - patch.sample(times - h)[0]) / (
                2 * h
            )
            np.testing.assert_allclose(derivative, v, atol=1e-9)
            self.assertLess(float(np.max(np.linalg.norm(v, axis=-1))), 0.25)
            self.assertTrue(np.all(rcs > 0))
            positions.append(p)
        positions = np.stack(positions)
        self.assertGreater(float(np.ptp(positions[:, 0, 0])), 1.15)
        self.assertAlmostEqual(float(np.ptp(positions[:, 0, 2])), 1.2)
        self.assertAlmostEqual(
            sum(float(p.sample(np.array(0.0))[2]) for p in patches), 0.12
        )
        self.assertEqual(len(set(round(p.phase, 8) for p in patches)), 6)

    def test_zero_velocity_trajectory_matches_constant_patch_rf(self):
        sim = Simulator(
            DummyNative(),
            effects=Effects(
                noise_rms=16,
                leakage=0,
                phase_noise_rad=0,
                channel_gain_std=0,
                channel_phase_std=0,
                multipath=True,
            ),
        )
        position = np.array([0.3, 3.0, 0.2])
        sample = lambda times: (
            np.broadcast_to(position, times.shape + (3,)),
            np.zeros(times.shape + (3,)),
            np.full(times.shape, 0.03),
        )
        a = sim.voltage(
            [Scatterer(position, np.zeros(3), 0.03, 0.3)],
            0.1,
            walls=((0, -3.0),),
            noise=False,
            leakage=False,
        )
        b = sim.voltage(
            [TrajectoryScatterer(sample, 0.3)],
            0.1,
            walls=((0, -3.0),),
            noise=False,
            leakage=False,
        )
        np.testing.assert_allclose(a, b, rtol=0, atol=1e-12)
