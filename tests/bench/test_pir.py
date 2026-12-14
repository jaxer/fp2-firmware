"""Isolated text fixtures: PIR holds are not human occupancy labels."""

import json
from pathlib import Path
import tempfile
import unittest

from tools.bench.analysis import analyze, main, timestamp
from tools.bench.pir import associate, parse


class PirTests(unittest.TestCase):
    def at(self, n):
        return f"2026-01-01T00:00:{n:02d}Z"

    def document(self, rows=None):
        return dict(
            version=1,
            sensors=[
                dict(
                    id="entrance",
                    hold_seconds=90,
                    intervals=rows
                    if rows is not None
                    else [dict(start=self.at(5), end=None)],
                ),
                dict(
                    id="room",
                    hold_seconds=3,
                    intervals=[dict(start=self.at(9), end=self.at(12))],
                ),
            ],
        )

    def test_motion_hold_and_unknown_end_do_not_generate_presence(self):
        r = parse(self.document(), timestamp)
        self.assertEqual(r["presence"], [])
        self.assertEqual([x["hold_seconds"] for x in r["onsets"]], [90, 3])
        self.assertIsNone(r["sensors"][0]["intervals"][0]["end"])
        self.assertEqual(len(r["onsets"]), 2)

    def test_duplicate_and_left_censored_intervals(self):
        row = dict(start=self.at(5), end=self.at(8), left_censored=True)
        r = parse(self.document([row, row]), timestamp)
        self.assertEqual(len(r["sensors"][0]["intervals"]), 1)
        self.assertEqual([x["sensor"] for x in r["onsets"]], ["room"])

    def test_overlap_invalid_hold_duplicate_id_and_naive_time_fail(self):
        cases = [
            self.document(
                [
                    dict(start=self.at(5), end=self.at(10)),
                    dict(start=self.at(9), end=None),
                ]
            )
        ]
        for hold in (0, -1, float("nan"), True):
            d = self.document()
            d["sensors"][0]["hold_seconds"] = hold
            cases.append(d)
        d = self.document()
        d["sensors"][1]["id"] = "entrance"
        cases.append(d)
        d = self.document()
        d["sensors"][0]["intervals"][0]["start"] = "2026-01-01T00:00:05"
        cases.append(d)
        for d in cases:
            with self.subTest(d=d), self.assertRaises(ValueError):
                parse(d, timestamp)

    def test_matching_reports_signed_lead_and_not_sensor_fall_latency(self):
        r = parse(self.document(), timestamp)
        t = timestamp(self.at(0))
        matches, periods = associate(
            r, [(t, False), (t + 4.4, True), (t + 15, False)], t, t + 30
        )
        self.assertAlmostEqual(matches[0]["radar_minus_pir_seconds"], -0.6, places=5)
        self.assertAlmostEqual(matches[1]["radar_minus_pir_seconds"], -4.6, places=5)
        self.assertEqual(periods, [(t + 4.4, t + 15)])
        self.assertNotIn("exit_seconds", matches[1])

    def test_initial_on_and_unmatched_edges_stay_censored(self):
        r = parse(self.document(), timestamp)
        t = timestamp(self.at(0))
        matches, periods = associate(r, [(t, True), (t + 15, False)], t, t + 30)
        self.assertTrue(all(x["status"] == "no_nearby_radar_rise" for x in matches))
        self.assertEqual(periods, [])

    def test_label_list_requires_explicit_human_label(self):
        with self.assertRaises(ValueError):
            parse([dict(start=self.at(0), end=self.at(10))], timestamp)
        r = parse([dict(start=self.at(0), end=self.at(10), present=True)], timestamp)
        self.assertEqual(len(r["presence"]), 1)
        self.assertEqual(r["onsets"], [])

    def test_cli_and_scoring_preserve_unknown_occupancy_and_camera_lead(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            camera = root / "camera"
            camera.mkdir()
            radar = root / "radar.log"
            rows = [
                dict(utc=self.at(i), kind="log", message="heartbeat") for i in range(21)
            ]
            rows += [
                dict(utc=self.at(i), kind="state", object_id="room_presence", value=v)
                for i, v in ((0, False), (4, True), (15, False))
            ]
            radar.write_text(
                "".join(
                    json.dumps(r) + "\n" for r in sorted(rows, key=lambda r: r["utc"])
                )
            )
            (camera / "labels-2026-01-01.ndjson").write_text(
                "".join(
                    json.dumps(dict(utc=self.at(i), n=int(6 <= i <= 8))) + "\n"
                    for i in range(21)
                )
            )
            pir = root / "pir.json"
            pir.write_text(json.dumps(self.document()))
            r = analyze(
                radar,
                camera,
                empty=[(timestamp(self.at(0)), timestamp(self.at(20)))],
                pir_document=self.document(),
            )
            self.assertEqual(
                r["agreement"],
                dict(
                    true_positive=3,
                    false_positive=0,
                    true_negative=9,
                    false_negative=0,
                    unknown=8,
                ),
            )
            self.assertEqual(r["literal_camera_agreement"]["false_positive"], 8)
            self.assertEqual(r["camera_visibility_latencies"][0]["entry_seconds"], -2)
            self.assertEqual(
                r["camera_visibility_latencies"][0]["entry_status"],
                "radar_precedes_camera",
            )
            out = root / "out.json"
            main(
                [
                    "--radar",
                    str(radar),
                    "--camera-dir",
                    str(camera),
                    "--pir",
                    str(pir),
                    "--output",
                    str(out),
                ]
            )
            report = json.loads(out.read_text())
            self.assertEqual(report["sources"][-1]["path"], str(pir))
            self.assertEqual(len(report["sources"][-1]["sha256"]), 64)
            before = pir.read_bytes()
            with self.assertRaises(SystemExit):
                main(
                    [
                        "--radar",
                        str(radar),
                        "--camera-dir",
                        str(camera),
                        "--pir",
                        str(pir),
                        "--output",
                        str(pir),
                    ]
                )
            self.assertEqual(pir.read_bytes(), before)
