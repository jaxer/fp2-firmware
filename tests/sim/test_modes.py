import unittest
import numpy as np
from sim.modes import Modes


class ModeTests(unittest.TestCase):
    def test_explicit_workers_and_persistent_history(self):
        profile = dict(
            range_step=0.125,
            velocity_step=0.05,
            stationary_bins=2,
            positive_phase=0,
            negative_phase=1,
        )
        with Modes(zero_model=True, sleep_profile=profile) as modes:
            rng = np.random.default_rng(6843)
            fall = rng.integers(-32, 33, (72, 12, 80, 2), dtype=np.int16)
            sleep = rng.integers(-32, 33, (2, 128, 48, 12, 2), dtype=np.int16)
            for frame in range(
                56
            ):  # Includes static detection and the full 20-frame presence history.
                points, counts, metrics = modes.fall_frame(fall, frame)
                self.assertEqual(len(points), sum(counts))
                self.assertLessEqual(len(points), 130)
                self.assertEqual(metrics[0], 0.0)  # Explicit bring-up model only.
                self.assertTrue(np.isfinite(metrics).all())
            for frame in range(31):  # Includes the fine history pass at frame 30.
                points, quality, heatmap = modes.sleep_frame(sleep)
                self.assertEqual(len(points), len(quality))
                self.assertLessEqual(len(points), 750)
                self.assertEqual(heatmap.shape, (187, 128))
            t = np.arange(300, dtype=np.float32) * 0.07
            phase = np.sin(t * (2 * np.pi * 0.3))
            iq = np.empty((300, 5, 12, 2), np.float32)
            iq[..., 0] = np.sin(phase)[:, None, None]
            iq[..., 1] = np.cos(phase)[:, None, None]
            for _ in range(2):
                self.assertEqual(modes.sleep_vitals(iq).nbytes, 652)

    def test_no_implicit_classifier(self):
        with self.assertRaises(ValueError):
            Modes()
