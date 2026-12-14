"""Radar build driver: TI command script, output lock, identity comparison and the simulator gate."""

import copy
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
from tools.build import build as builder
from tools.build.images import compare
from tools.build.verification import sim_gate

ROOT = Path(__file__).resolve().parents[2]


class BuildDriverTests(unittest.TestCase):
    def test_ti_source_speed_and_link_order_are_explicit(self):
        with tempfile.TemporaryDirectory(
            dir=ROOT / ".tools", prefix="ti-command-"
        ) as tmp:
            # Command generation is host-only; no licensed compiler is needed.
            fake = Path(tmp) / "fake-cgt/bin"
            fake.mkdir(parents=True)
            (fake / "cl6x").write_bytes(b"")
            with (
                patch.dict(os.environ, FP2_TI_CGT=str(fake.parent)),
                patch.object(builder, "run"),
            ):
                builder.ti("normal", Path(tmp), report="all")
            script = (Path(tmp) / "build.sh").read_text()
            subprocess.run(["sh", "-n", Path(tmp) / "build.sh"], check=True)
            self.assertIn("--opt_for_speed=0 -k -mw", script)
            self.assertIn("--opt_for_speed=4 -k -mw", script)
            self.assertIn("dss_app.obj mailbox.obj mailbox_port.obj", script)
            self.assertLess(
                script.index("-c /r/" + builder.SOURCES.relative("mailbox.c")),
                script.index("-c /r/" + builder.SOURCES.relative("dss_app.c")),
            )

    def test_single_file_report_uses_the_same_speed_policy_as_its_application(self):
        with tempfile.TemporaryDirectory(
            dir=ROOT / ".tools", prefix="ti-report-"
        ) as tmp:
            fake = Path(tmp) / "fake-cgt/bin"
            fake.mkdir(parents=True)
            (fake / "cl6x").write_bytes(b"")
            with (
                patch.dict(os.environ, FP2_TI_CGT=str(fake.parent), COLD_SPEED="2"),
                patch.object(builder, "run"),
            ):
                builder.ti("sleep", Path(tmp), report="dss_sleep_cloud.c")
                self.assertIn(
                    "--opt_for_speed=2 -k -mw", (Path(tmp) / "build.sh").read_text()
                )
                builder.ti("normal", Path(tmp), report="dss_angle.c")
                self.assertIn(
                    "--opt_for_speed=4 -k -mw", (Path(tmp) / "build.sh").read_text()
                )

    def test_output_lock_rejects_concurrent_writer(self):
        with tempfile.TemporaryDirectory(dir=ROOT / ".tools") as tmp:
            with builder.locked(tmp), self.assertRaises(ValueError):
                with builder.locked(tmp):
                    self.fail("second writer acquired the same output")

    def test_identity_checks_missing_hash_and_load_order(self):
        before = dict(
            version=1,
            generation=1,
            bank="a",
            artifacts={
                "normal.rprc": dict(
                    sha256="known", entrypoint=4, loads=[{"address": 0}, {"address": 4}]
                )
            },
        )
        self.assertEqual(compare(before, copy.deepcopy(before)), [])
        for mutate in (
            lambda x: x["artifacts"].clear(),
            lambda x: x["artifacts"]["normal.rprc"].update(sha256="changed"),
            lambda x: x["artifacts"]["normal.rprc"]["loads"].reverse(),
        ):
            after = copy.deepcopy(before)
            mutate(after)
            self.assertEqual(compare(before, after), ["normal.rprc"])

    def test_sim_gate_rejects_truncation_missing_metric_and_noise(self):
        baseline = dict(
            seed=1,
            effects={},
            waveform={},
            sensitivity=2,
            bench="known",
            truncated=False,
            scores={
                "empty": {"false_points_per_frame": 0},
                "walking": {"detection_probability": 1},
            },
        )
        sim_gate(baseline, baseline)
        for key, value in [("truncated", True), ("seed", 2)]:
            other = copy.deepcopy(baseline)
            other[key] = value
            with self.assertRaises(ValueError):
                sim_gate(other, baseline)
        other = copy.deepcopy(baseline)
        other["scores"]["empty"]["false_points_per_frame"] = 0.01
        with self.assertRaises(ValueError):
            sim_gate(other, baseline)

    def test_bench_requires_profile_and_command_before_any_device_access(self):
        for args in ([], ["--device", "missing-profile"], ["status"]):
            result = subprocess.run(
                [sys.executable, ROOT / "project.py", "bench", *args],
                capture_output=True,
                text=True,
            )
            self.assertNotEqual(result.returncode, 0)

    def test_report_does_not_remove_linked_image_and_shared_core_is_preserved(self):
        with tempfile.TemporaryDirectory(dir=ROOT / ".tools") as tmp:
            out = Path(tmp)
            (out / "dss.out").write_bytes(b"previous image")
            with patch.object(builder, "ti"):
                builder.build("dss", output=out, report="dss_angle.c")
            self.assertEqual((out / "dss.out").read_bytes(), b"previous image")
            with patch.object(builder, "gcc"):
                builder.build("mss", compiler="gcc", output=out)
            self.assertTrue((out / "dss.out").exists())
