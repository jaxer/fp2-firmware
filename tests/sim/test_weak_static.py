"""Supplemental views preserve original detections, heatmaps and history."""

import struct
import unittest
import numpy as np
from sim.native import Native
from sim.model import Effects, Simulator, Scatterer


class SupplementalStaticTests(unittest.TestCase):
    def test_original_views_and_point_prefix_are_unchanged(self):
        baseline = Native(diagnostics=True, weak_static=False)
        extra = Native(
            diagnostics=True,
            static_elevation_groups=True,
            static_coherent_chirps=8,
            static_proposal_filter=True,
        )
        try:
            model = Simulator(baseline, 128, Effects(multipath=False))
            observed_points = 0
            for frame in range(12):
                t = frame * 0.1
                objects = [
                    Scatterer(
                        np.array([0.2, 2.8 + 0.3 * t, 0.0]),
                        np.array([0.0, 0.3, 0.0]),
                        0.4,
                    )
                ]
                if frame >= 9:
                    objects.append(
                        Scatterer(np.array([0.4, 3.2, -0.8]), np.zeros(3), 0.4)
                    )
                cube = baseline.range(model.adc(objects, t))
                first, first_message = baseline.replay_dss(cube, frame, 3, 0x7E1000)
                second, second_message = extra.replay_dss(cube, frame, 3, 0x7E1000)
                counts = struct.unpack_from("<2I", first_message, 8)
                extra_counts = struct.unpack_from("<2I", second_message, 8)
                self.assertEqual(counts[0], extra_counts[0])
                self.assertGreaterEqual(sum(extra_counts), sum(counts))
                self.assertLessEqual(sum(extra_counts), min(130, sum(counts) + 1))
                self.assertEqual(
                    first[: sum(counts)].tobytes(), second[: sum(counts)].tobytes()
                )
                observed_points += sum(counts)
                original = baseline.probe()[0]
                supplemented = extra.probe()[0]
                self.assertEqual(supplemented.shape[0], 636 if frame > 8 else 424)
                self.assertEqual(original.tobytes(), supplemented[:424].tobytes())
                old_history, old_conditioned, old_antenna, old_cursor = (
                    baseline.dss_state()
                )
                new_history, new_conditioned, new_antenna, new_cursor = (
                    extra.dss_state()
                )
                self.assertEqual(old_history.tobytes(), new_history.tobytes())
                self.assertEqual(old_conditioned.tobytes(), new_conditioned.tobytes())
                self.assertEqual((old_antenna, old_cursor), (new_antenna, new_cursor))
            self.assertGreater(observed_points, 0)
        finally:
            baseline.close()
            extra.close()

    def test_sensitivity_switches_keep_original_prefix_and_retained_buffer(self):
        baseline, extra = Native(weak_static=False), Native(weak_static=True)
        try:
            model = Simulator(baseline, 256, Effects(multipath=False))
            for frame in range(24):
                t = frame * 0.1
                objects = [
                    Scatterer(
                        np.array([0.4, 3.0, -0.8]), np.array([0.0, 0.01, 0.0]), 0.4
                    )
                ]
                cube = baseline.range(model.adc(objects, t))
                mode = frame % 5
                first, first_message = baseline.replay_dss(cube, frame, mode, 0x7E1000)
                second, second_message = extra.replay_dss(cube, frame, mode, 0x7E1000)
                counts = struct.unpack_from("<2I", first_message, 8)
                extra_counts = struct.unpack_from("<2I", second_message, 8)
                self.assertEqual(counts[0], extra_counts[0])
                self.assertLessEqual(sum(extra_counts), min(130, sum(counts) + 1))
                self.assertEqual(
                    first[: sum(counts)].tobytes(), second[: sum(counts)].tobytes()
                )
                old, new = baseline.dss_state(), extra.dss_state()
                for a, b in zip(old[:2], new[:2]):
                    self.assertEqual(a.tobytes(), b.tobytes())
                self.assertEqual(old[2:], new[2:])
        finally:
            baseline.close()
            extra.close()
