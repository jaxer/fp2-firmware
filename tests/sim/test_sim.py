import json
from pathlib import Path
import tempfile
import unittest
import numpy as np
from sim.native import Native, calibration_record
from sim.model import Simulator, Effects, Scatterer
from sim.recording import Recording, write
from sim.metrics import Scorer
from sim.scenarios import SCENARIOS


class BenchTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.native = Native()

    @classmethod
    def tearDownClass(cls):
        cls.native.close()

    def test_crossings_and_ten_minute_truth(self):
        for name in ("two_crossing", "three_crossing"):
            scenario = next(s for s in SCENARIOS if s.name == name)
            # travel=sin(.3*(t-2)+.5): all distinct paths meet here.
            t = 2 + (np.pi - 0.5) / 0.3
            positions = list(scenario.truth(t).values())
            for p in positions[1:]:
                np.testing.assert_allclose(p, positions[0], atol=1e-12)
            self.assertGreater(
                np.linalg.norm(
                    list(scenario.truth(t + 1).values())[0]
                    - list(scenario.truth(t + 1).values())[1]
                ),
                0.1,
            )
        still = next(s for s in SCENARIOS if s.name == "still_10min")
        self.assertEqual(sum(bool(still.truth(i * 0.1)) for i in range(6120)), 6000)

    def test_seed_and_channel_calibration(self):
        n = self.native
        n.reset(calibration_record(np.exp(1j * np.arange(12) * 0.1)))
        a, b = Simulator(n, 3), Simulator(n, 3)
        scatterers = [Scatterer(np.array([0.3, 3.0, 0.2]), np.zeros(3))]
        np.testing.assert_array_equal(a.adc(scatterers), b.adc(scatterers))
        corrupt = bytearray(n.record)
        corrupt[1] ^= 1
        with self.assertRaises(ValueError):
            n.reset(bytes(corrupt))
        n.reset()

    def test_normal_far_range_noise_gate_and_strong_targets(self):
        n = self.native
        n.reset()
        effects = Effects(
            snr_db=30,
            leakage=0,
            phase_noise_rad=0,
            channel_gain_std=0,
            channel_phase_std=0,
            multipath=False,
        )
        sim = Simulator(n, 12, effects)
        # Isolated thermal-noise fixture; includes both passes after warmup.
        # A zero threshold tail produced dozens of far points per pass.
        for frame in range(12):
            points, _, _ = n.frame(n.range(sim.adc([])), frame)
            self.assertEqual(len(points), 0, f"noise-only frame {frame}")
        # Apply a noise threshold, not a range cutoff: strong moving targets
        # remain detectable on both sides of 180 and at the upper scan edge.
        for range_bin in (179, 180, 190, 207):
            with self.subTest(range_bin=range_bin):
                n.reset()
                sim = Simulator(n, 12, effects)
                distance = range_bin * sim.w.range_bin
                target = Scatterer(
                    np.array([0.0, distance, 0.0]), np.array([0.0, 0.4, 0.0])
                )
                points, _, _ = n.frame(n.range(sim.adc([target])), 0)
                self.assertTrue(np.any(abs(points[:, 0] - distance) < 0.1))

    def test_recorded_adc_and_cube_have_identical_stateful_outputs(self):
        n = self.native
        n.reset()
        sim = Simulator(n, 55, Effects(multipath=False))
        # Isolated fixture only. Never injected into a device or shared system.
        adc = np.stack(
            [
                sim.adc(
                    [Scatterer(np.array([0.0, 3.0, 0.0]), np.array([0.0, 0.4, 0.0]))]
                )
                for _ in range(12)
            ]
        )
        cubes = np.stack([n.range(a) for a in adc])
        expected = [n.frame(c, i) for i, c in enumerate(cubes)]
        with tempfile.TemporaryDirectory() as tmp:
            for kind, data in [("adc", adc), ("cube", cubes)]:
                path = Path(tmp) / kind
                write(
                    path,
                    data,
                    kind,
                    n.record,
                    range(12),
                    {"source": "isolated unit test"},
                )
                rec = Recording(path)
                n.reset(rec.record)
                for i, frame in enumerate(rec.frames):
                    actual = n.frame(n.range(frame) if kind == "adc" else frame, i)
                    np.testing.assert_array_equal(actual[0], expected[i][0])
                    np.testing.assert_array_equal(actual[1], expected[i][1])
                    self.assertEqual(actual[2], expected[i][2])
            (path / "truth.json").write_text(json.dumps([{"4": [0, 3, 0]}] * 12))
            self.assertEqual(list(Recording(path).truth[0]), [4])
            meta = json.loads((path / "manifest.json").read_text())
            meta["waveform"]["slope_hz_s"] *= 2
            (path / "manifest.json").write_text(json.dumps(meta))
            with self.assertRaisesRegex(ValueError, "waveform mismatch"):
                Recording(path)

    def test_metrics_identity_ghost_latency_and_missing_detection(self):
        s = Scorer()
        point = np.array([[3.0, 0.0, 0.0, 0.0, 10.0], [8.0, 0.0, 0.0, 0.0, 1.0]])
        t = {0: np.array([0.0, 3.0, 0.0])}
        track = np.array([[0.0, 3.0, 0.0, 0.0, 1.0, 1.0, 2.0]])
        empty_p, empty_t = np.empty((0, 5)), np.empty((0, 7))
        s.add(0, t, point, empty_t, 0)
        s.add(0.1, t, point, track, 2)
        track[0, 4] = 2
        s.add(0.2, t, point, track, 2)
        s.add(0.3, {}, empty_p, track, 2)
        s.add(0.4, {}, empty_p, empty_t, 0)
        r = s.result()
        self.assertEqual(r["id_switches"], 1)
        self.assertEqual(r["detection_probability"], 1)
        self.assertAlmostEqual(r["track_continuity"], 2 / 3)
        self.assertAlmostEqual(r["entry_latency_s"], 0.1)
        self.assertAlmostEqual(r["leave_latency_s"], 0.1)
        self.assertAlmostEqual(r["ghost_rate"], 0.5)
        missing = Scorer()
        missing.add(0, t, empty_p, empty_t, 0)
        self.assertEqual(missing.result()["unresolved_entries"], 1)
        self.assertIsNone(missing.result()["range_mae_m"])

    def test_optional_position_error_uses_highest_snr_match(self):
        scorer = Scorer(position_error=True)
        # Both match the same truth; the less accurate point has higher SNR.
        points = np.array([[3.01, 0.0, 0.0, 0.0, 1.0], [3.2, 0.0, 0.0, 0.0, 10.0]])
        scorer.add(0, {0: np.array([0.0, 3.0, 0.0])}, points, np.empty((0, 7)), 0)
        self.assertAlmostEqual(scorer.result()["position_mae_m"], 0.2)
        default = Scorer()
        default.add(0, {0: np.array([0.0, 3.0, 0.0])}, points, np.empty((0, 7)), 0)
        self.assertNotIn("position_mae_m", default.result())
