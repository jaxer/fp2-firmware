"""Isolated text fixtures; no camera image or device input is opened."""

import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from tools.bench.analysis import (
    Series,
    analyze,
    camera_inputs,
    interval,
    main,
    snapshot,
    timestamp,
)


class CameraTruthTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="camera-truth-")
        self.path = Path(self.temp.name)
        self.camera = self.path / "metadata"
        self.camera.mkdir()
        self.radar = self.path / "soak.log"
        self.labels = self.camera / "labels-2026-01-01.ndjson"
        self.loads = self.camera / "host-load-2026-01-01.ndjson"

    def tearDown(self):
        self.temp.cleanup()

    def write(self, path, rows):
        path.write_text("".join(json.dumps(r) + "\n" for r in rows))

    def time(self, n):
        return f"2026-01-01T00:00:{n:02d}+00:00"

    def fixture(self):
        rows = [
            dict(utc=self.time(i), kind="log", message="heartbeat") for i in range(21)
        ]
        for i, value in ((0, False), (5, True), (16, False)):
            rows.append(
                dict(
                    utc=self.time(i),
                    kind="state",
                    object_id="room_presence",
                    value=value,
                )
            )
        rows.append(dict(utc=self.time(1), kind="log", message="bench 2e=00000064"))
        rows += [
            dict(
                utc=self.time(i),
                kind="state",
                object_id="native_zone_2_occupancy",
                value=v,
            )
            for i, v in ((7, True), (8, False))
        ]
        self.write(self.radar, sorted(rows, key=lambda r: r["utc"]))
        self.write(
            self.labels,
            [dict(utc=self.time(i), n=int(3 <= i <= 10), humans=[]) for i in range(21)],
        )
        self.write(
            self.loads,
            [
                dict(
                    utc=self.time(i),
                    load="{ 8.0 6 4 }",
                    cpu_user_sys_idle="40% 20% 40%",
                )
                for i in (0, 10, 20)
            ],
        )

    def test_literal_and_conservative_denominators_and_latencies(self):
        self.fixture()
        result = analyze(self.radar, self.camera)
        self.assertEqual(
            result["agreement"],
            dict(
                true_positive=6,
                false_positive=0,
                true_negative=0,
                false_negative=2,
                unknown=12,
            ),
        )
        self.assertEqual(
            result["literal_camera_agreement"],
            dict(
                true_positive=6,
                false_positive=5,
                true_negative=7,
                false_negative=2,
                unknown=0,
            ),
        )
        event = result["camera_visibility_latencies"][0]
        self.assertEqual(event["entry_seconds"], 2)
        self.assertEqual(event["exit_seconds"], 6)
        self.assertEqual(
            [(r["zone"], r["occupied"]) for r in result["radar_zone_edges"]],
            [(2, True), (2, False)],
        )
        self.assertEqual(
            result["acquisition_reports"]["max_serviced_start_gap_ms"], 100
        )
        self.assertIsNone(result["acquisition_reports"]["max_delivery_gap_ms"])
        self.assertEqual([r["seconds"] for r in result["disagreements"]], [2])

    def test_explicit_vacancy_never_overrides_visible_person(self):
        self.fixture()
        r = analyze(
            self.radar,
            self.camera,
            empty=[interval(self.time(0) + "/" + self.time(20))],
        )
        self.assertEqual(r["agreement"]["false_positive"], 5)
        self.assertEqual(r["agreement"]["true_positive"], 6)
        self.assertEqual(r["agreement"]["unknown"], 0)

    def test_reference_positive_beats_empty_and_reference_negative_is_explicit(self):
        self.fixture()
        bounds = interval(self.time(11) + "/" + self.time(14))
        r = analyze(
            self.radar,
            self.camera,
            empty=[interval(self.time(0) + "/" + self.time(20))],
            pir=[(*bounds, True)],
        )
        self.assertEqual(r["agreement"]["true_positive"], 9)
        self.assertEqual(r["agreement"]["false_positive"], 2)

    def test_camera_gaps_do_not_become_negative_labels(self):
        self.fixture()
        self.write(
            self.labels, [dict(utc=self.time(0), n=0), dict(utc=self.time(20), n=1)]
        )
        r = analyze(self.radar, self.camera)
        self.assertEqual(r["agreement"]["unknown"], 20)
        self.assertEqual(r["literal_camera_agreement"]["unknown"], 17)

    def test_utc_offsets_and_past_only_lookup(self):
        self.assertEqual(
            timestamp("2026-01-01T02:00:00+02:00"), timestamp(self.time(0))
        )
        with self.assertRaises(ValueError):
            timestamp("2026-01-01T00:00:00")
        values = Series([(2, {"value": 1}), (2, {"value": 2}), (1, {"value": 0})])
        self.assertIsNone(values.at(0))
        self.assertEqual(values.at(2), {"value": 2})
        self.assertIsNone(values.at(10, 2))

    def test_partial_tail_ignored_but_bad_complete_row_fails(self):
        self.radar.write_bytes(b'{"utc":"one"}\n{"broken":')
        rows, source = snapshot(self.radar)
        self.assertEqual(rows, [dict(utc="one")])
        self.assertEqual(source["ignored_tail_bytes"], 10)
        self.radar.write_bytes(b"{broken}\n")
        with self.assertRaisesRegex(ValueError, "invalid complete"):
            snapshot(self.radar)

    def test_camera_inventory_and_input_guards_never_open_images(self):
        self.fixture()
        # A same-named unrelated text file is not selected by metadata patterns.
        (self.camera / "notes.txt").write_text("not a camera input")
        self.assertEqual(camera_inputs(self.camera), ([self.labels], [self.loads]))
        with self.assertRaises(ValueError):
            snapshot(self.path / "frames" / "private.jpg")
        with patch.object(
            Path, "open", side_effect=AssertionError("must reject before open")
        ):
            with self.assertRaises(ValueError):
                snapshot(self.path / "private.jpg")
            with self.assertRaises(ValueError):
                camera_inputs(self.path / "frames")

    def test_cli_writes_separate_report_and_refuses_input_overwrite(self):
        self.fixture()
        out = self.path / "result.json"
        args = [
            "--radar",
            str(self.radar),
            "--camera-dir",
            str(self.camera),
            "--output",
            str(out),
        ]
        main(args)
        self.assertEqual(json.loads(out.read_text())["window"]["scored_seconds"], 20)
        before = self.labels.read_bytes()
        with self.assertRaises(SystemExit):
            main(args[:-1] + [str(self.labels)])
        self.assertEqual(self.labels.read_bytes(), before)
        with self.assertRaises(SystemExit):
            main(args[:-1] + [str(self.path / "private.jpg")])
        self.assertFalse((self.path / "private.jpg").exists())

    def test_load_cohorts_and_lags_are_reported_without_causal_claims(self):
        self.fixture()
        r = analyze(
            self.radar,
            self.camera,
            empty=[interval(self.time(11) + "/" + self.time(20))],
        )
        load = r["radar_vs_host_load"][0]
        self.assertEqual(load["cohorts"]["conservative_empty"]["high"]["seconds"], 9)
        self.assertEqual(
            load["cohorts"]["conservative_empty"]["high"]["presence_seconds"], 5
        )
        self.assertEqual(
            [v["lag_seconds"] for v in r["radar_vs_host_load"]], [0, 60, 300]
        )
        self.assertEqual(
            r["radar_vs_host_load"][1]["cohorts"]["all"]["high"]["seconds"], 0
        )

    def test_entry_when_already_on_is_not_claimed_zero_latency(self):
        self.fixture()
        rows = [json.loads(l) for l in self.radar.read_text().splitlines()]
        for row in rows:
            if row.get("kind") == "state":
                row["value"] = True
        self.write(self.radar, rows)
        event = analyze(self.radar, self.camera)["camera_visibility_latencies"][0]
        self.assertEqual(event["entry_status"], "already_on_left_censored")
        self.assertIsNone(event["entry_seconds"])
        self.assertEqual(event["exit_status"], "right_censored")

    def test_failed_camera_fetch_is_unknown_and_breaks_previous_positive_hold(self):
        from tools.bench.analysis import read_camera, camera_episodes

        self.fixture()
        rows = [json.loads(line) for line in self.labels.read_text().splitlines()]
        rows[6] = {"utc": self.time(6), "error": "frame fetch failed"}
        rows[7] = {"utc": self.time(7), "n": 1, "error": "detector unavailable"}
        self.write(self.labels, rows)
        camera, _ = read_camera([self.labels])
        self.assertIsNone(camera.at(timestamp(self.time(6))))
        self.assertIsNone(camera.at(timestamp(self.time(7))))
        result = analyze(self.radar, self.camera)
        self.assertEqual(result["literal_camera_agreement"]["unknown"], 2)
        self.assertEqual(result["coverage"]["camera_unknown_samples"], 2)
        self.assertEqual(result["agreement"]["unknown"], 14)
        self.assertEqual(camera_episodes(Series([(0, None), (1, 0)]), 0, 2), [])

    def test_named_motion_explains_only_false_positive_candidates(self):
        self.fixture()
        document = dict(
            version=1,
            intervals=[
                dict(name="blind", start=self.time(0), end=self.time(14)),
                dict(name="second source", start=self.time(12), end=self.time(15)),
            ],
        )
        result = analyze(
            self.radar,
            self.camera,
            empty=[interval(self.time(0) + "/" + self.time(20))],
            motion_document=document,
        )
        self.assertEqual(result["agreement"]["explained_positive"], 4)
        self.assertEqual(result["agreement"]["false_positive"], 1)
        self.assertEqual(result["reference_agreement"]["false_positive"], 5)
        self.assertEqual(result["agreement"]["false_negative"], 2)
        self.assertEqual(result["agreement"]["true_positive"], 6)
        self.assertEqual(sum(result["agreement"].values()), 20)
        unknown = analyze(self.radar, self.camera, motion_document=document)
        self.assertEqual(unknown["agreement"]["explained_positive"], 0)
        self.assertEqual(unknown["agreement"]["unknown"], 12)

    def test_load_steps_use_explicit_phase_and_leave_missing_births_unknown(self):
        from tools.bench.analysis import read_steps

        self.fixture()
        path = self.path / "steps.ndjson"
        self.write(
            path,
            [
                dict(utc=self.time(0), phase="rest"),
                dict(utc=self.time(10), phase="load"),
            ],
        )
        steps, source = read_steps(path)
        result = analyze(self.radar, self.camera, load_steps=steps)["load_steps"]
        self.assertEqual(result["by_phase"]["rest"]["presence_seconds"], 5)
        self.assertEqual(result["by_phase"]["load"]["presence_seconds"], 6)
        self.assertEqual(result["by_phase"]["load"]["seconds"], 10)
        self.assertEqual(
            result["by_phase"]["load"]["birth_counter_observed_seconds"], 0
        )
        self.assertEqual([r["phase"] for r in result["steps"]], ["rest", "load"])
        self.write(
            path,
            [
                dict(utc=self.time(0), phase="rest"),
                dict(utc=self.time(0), phase="load"),
            ],
        )
        with self.assertRaisesRegex(ValueError, "unique UTC"):
            read_steps(path)
        self.write(path, [dict(utc=self.time(0), phase="busy")])
        with self.assertRaisesRegex(ValueError, "rest or load"):
            read_steps(path)

    def test_reference_input_cannot_be_overwritten_by_cli(self):
        self.fixture()
        motion = self.path / "motion.json"
        steps = self.path / "steps.ndjson"
        motion.write_text(json.dumps(dict(version=1, intervals=[])))
        self.write(steps, [dict(utc=self.time(0), phase="rest")])
        args = [
            "--radar",
            str(self.radar),
            "--camera-dir",
            str(self.camera),
            "--motion-sources",
            str(motion),
            "--load-steps",
            str(steps),
        ]
        before = motion.read_bytes()
        with self.assertRaises(SystemExit):
            main([*args, "--output", str(motion)])
        self.assertEqual(motion.read_bytes(), before)
        out = self.path / "out.json"
        main([*args, "--output", str(out)])
        result = json.loads(out.read_text())
        self.assertEqual(len(result["load_steps"]["steps"]), 1)
        self.assertIn("motion.json", [row["file"] for row in result["sources"]])

    def test_load_step_birth_coverage_counts_updates_not_an_indefinite_held_zero(self):
        self.fixture()
        rows = [json.loads(line) for line in self.radar.read_text().splitlines()]
        rows.extend(
            dict(utc=self.time(i), kind="log", message=f"bench 11={n:08x}")
            for i, n in ((0, 3), (12, 5))
        )
        self.write(self.radar, sorted(rows, key=lambda r: r["utc"]))
        steps = [(timestamp(self.time(0)), "rest"), (timestamp(self.time(10)), "load")]
        phases = analyze(self.radar, self.camera, load_steps=steps)["load_steps"][
            "by_phase"
        ]
        self.assertEqual(phases["load"]["observed_births"], 2)
        self.assertEqual(phases["load"]["birth_counter_observed_seconds"], 1)
        self.assertEqual(phases["rest"]["birth_counter_observed_seconds"], 0)

    def test_reference_aliases_cannot_open_an_image_or_secret_file(self):
        from tools.bench.analysis import read_document

        for name in ("private.jpg", "secrets.yaml"):
            alias = self.path / (name + ".json")
            alias.symlink_to(self.path / name)
            with patch.object(
                Path, "open", side_effect=AssertionError("must reject before open")
            ):
                with self.assertRaises(ValueError):
                    snapshot(alias)
                with self.assertRaises(ValueError):
                    read_document(alias)
