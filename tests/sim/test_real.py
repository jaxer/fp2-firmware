"""Physics/rounding units plus an opt-in immutable real-frame regression."""

import unittest
import numpy as np
from sim.native import Native
from sim.model import Simulator, Effects, Scatterer
from sim.real import (
    iq16,
    range_response,
)


class SuperpositionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.native = Native(capon_lags=False)

    @classmethod
    def tearDownClass(cls):
        cls.native.close()

    def test_rounding_saturation_and_weak_fractional_adc(self):
        q, clipped = iq16(np.array([1.5 + 2.5j, 40000 - 40000j]))
        np.testing.assert_array_equal(q, [[2, 2], [-32768, 32767]])
        self.assertEqual(clipped, 2)
        sim = Simulator(
            self.native,
            1,
            Effects(
                noise_rms=10,
                leakage=0,
                phase_noise_rad=0,
                channel_gain_std=0,
                channel_phase_std=0,
                multipath=False,
            ),
        )
        at = Scatterer(np.array([0.0, 3.0, 0.0]), np.array([0.0, 0.5, 0.0]), 0.0001)
        self.assertFalse(
            np.any(sim.adc([at], noise=False))
        )  # Never quantize this weak signal alone.
        response = range_response(self.native, sim, [at])
        self.assertGreater(float(np.max(abs(response))), 0.5)
        self.assertEqual(
            int(np.argmax(np.mean(abs(response) ** 2, axis=(1, 2)))),
            round(3 / sim.w.range_bin),
        )
        np.testing.assert_array_equal(range_response(self.native, sim, []), 0)

    def test_history_mean_against_native_commit(self):
        rng = np.random.default_rng(92)
        cube = rng.integers(-30000, 30000, (212, 72, 12, 2), dtype=np.int16)
        history, conditioned, antenna, oldest = self.native.dss_state()
        history.fill(0)
        self.native.restore_dss(history, conditioned, antenna, oldest)
        self.native.replay_dss(cube, 100, 3, 0x7E1000)
        actual, _, _, _ = self.native.dss_state()
        expected = (cube[:, :64].astype(np.int64).sum(1) // 64)[..., ::-1].astype("<i2")
        np.testing.assert_array_equal(actual[:, :, oldest], expected)
