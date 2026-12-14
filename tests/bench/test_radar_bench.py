"""Bench orchestration with synthetic edge fixtures only: never connect to hardware."""

from tools.build.source_paths import FirmwareSources
import argparse
import contextlib
import dataclasses
import hashlib
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import types
import unittest
from unittest.mock import AsyncMock, patch

from tools.bench.profile import (
    Profile,
    BenchError,
    BOOT_REGIONS,
    FLASH_BYTES,
    check_image,
    generation_one_available,
    write_json,
)
from tools.bench.reports import Decoder, SLOTS, MAGIC, frame_rate, timing_report
from tools.bench.runner import Runner
from tools.bench.transports import ESPHome, Flashrom, Process
from tools.bench import cli

ROOT = Path(__file__).resolve().parents[2]


def profile(directory):
    p = Path(directory)
    good = p / "good.bin"
    good.write_bytes(b"\xff" * FLASH_BYTES)
    return Profile(
        path=p / "device.json",
        name="unit",
        host="unit.invalid",
        serial="/not-a-device",
        flash_chip="unit-chip",
        secrets_file=p / "NEVER-READ.yaml",
        known_good=good,
        known_good_sha256=hashlib.sha256(good.read_bytes()).hexdigest(),
        application_bundle=p / "unit.bundle",
        action_timeout=0.01,
        connect_timeout=0.1,
    )


def snapshot(
    decoder, frame=10, *, total=29000000, missing=None, sequence=None, stamp=0
):
    values = dict(
        sequence=2 * frame if sequence is None else sequence,
        magic=MAGIC,
        frame=frame,
        total=total,
        dynamic_points=2,
        static_points=3,
        extra_points=1,
        extra_attempts=4,
        condition=1234,
    )
    for i, name in enumerate(SLOTS):
        if i != missing:
            decoder.ingest(
                dict(
                    kind="log",
                    t=stamp,
                    message=f"[I][fp2:1]: bench {0x60 + i:02x}={values.get(name, 0):08x}",
                )
            )


class FakeAPI:
    def __init__(self, decoder):
        self.decoder = decoder
        self.calls = []
        self.info = {"name": "unit"}
        self.upload_errors = []
        self.probe_errors = []

    async def connect(self):
        self.calls.append("connect")

    def require(self, *names):
        pass

    async def scene(self, value=None):
        self.calls.append(("scene", value))
        if not hasattr(self, "current_scene"):
            self.current_scene = 3
        if value is not None:
            self.current_scene = value
        return self.current_scene

    async def sleep_desk(self, enabled=None, **kwargs):
        if not hasattr(self, "desk"):
            self.desk = False
        self.calls.append(("desk", enabled))
        if enabled is not None:
            self.desk = enabled
        return self.desk

    async def sleep_setting(self, attribute, **kwargs):
        self.calls.append(("setting", attribute))
        return dict(attribute=attribute, status=0, t=0)

    async def hold(self, held):
        self.calls.append(("hold", held))

    async def upload(self, bundle, generation):
        self.calls.append(("upload", generation))
        if self.upload_errors:
            error = self.upload_errors.pop(0)
            if error:
                raise error
        if hasattr(self, "programmer"):
            self.programmer.current = generation

    async def reset_context(self):
        self.calls.append("reset-context")

    async def probe(self):
        self.calls.append("probe")
        if self.probe_errors:
            raise self.probe_errors.pop(0)

    async def trial(self, generation, previous):
        self.calls.append(("trial", generation, previous))
        for t, command in [(1, 1), (2, 1), (3, 2)]:
            self.decoder.ingest(
                dict(
                    kind="log",
                    t=t,
                    message=f"Release reply: command={command} generation={generation} frames={t * 10}",
                )
            )

    async def health_window(self, generation, seconds=5):
        self.calls.append(("health-window", generation, seconds))
        fps = 1000 / 70 if getattr(self, "current_scene", 3) == 9 else 10
        for i in range(6):
            self.decoder.ingest(
                dict(
                    kind="log",
                    t=10 + i * seconds / 5,
                    message=f"Release reply: command=1 generation={generation} frames={32 + round(fps * i * seconds / 5)}",
                )
            )
        return "request_radar_release_status"

    async def observe(self, seconds, **kwargs):
        self.calls.append(("observe", seconds))
        for i in range(3):
            snapshot(self.decoder, frame=40 + 10 * i, stamp=5 + i)
            self.decoder.ingest(
                dict(kind="log", t=5 + i, message=f"bench 56={100 + i * 10:08x}")
            )
        return {"entities": []}


class FakeProgrammer:
    def __init__(self):
        self.calls = []
        self.error = None
        self.read_error = None
        self.current = 0

    async def write_verified(self, image):
        self.calls.append(("write", str(image)))
        if self.error:
            raise self.error
        from tools.bench.profile import generation_state

        self.current = generation_state(Path(image).read_bytes())["current"]

    async def read(self, image):
        self.calls.append(("read", str(image)))
        if self.read_error:
            raise self.read_error
        raw = bytearray(b"\xff" * FLASH_BYTES)
        if self.current:
            raw[0x540000 + 32 * (self.current - 1)] = 0
        Path(image).write_bytes(raw)

    async def read_releases(self, image):
        await self.read(image)


class FakeArtifacts:
    def __init__(self, profile):
        self.profile = profile
        self.error = None
        self.calls = []

    async def preflight(self, **kwargs):
        pass

    async def replay_preflight(self):
        pass

    async def prepare_sleep_replay(self, output):
        self.calls.append(("prepare-sleep-replay", str(output)))

    async def replay_sleep(self, log, *, since):
        return dict(records=[])

    async def sleep_sources_preflight(self):
        self.calls.append(("sleep-sources-preflight",))

    def verify_installed(self, bundle, flash, generation):
        self.calls.append(("verify-installed", generation))
        return dict(
            generation=generation,
            bundle_sha256=hashlib.sha256(Path(bundle).read_bytes()).hexdigest(),
            byte_verified=True,
        )

    async def build(self, output, **kwargs):
        self.calls.append(("build", kwargs))
        return {"memory": {}}

    async def release_bundle(self, cores, output, app):
        Path(output).parent.mkdir(parents=True, exist_ok=True)
        Path(output).write_bytes(b"unit-bundle")
        return Path(output)

    async def capture(self, output):
        Path(output).mkdir(parents=True, exist_ok=True)
        image = Path(output) / "capture.bin"
        image.write_bytes(self.profile.known_good_bytes())
        return image, {}

    async def extract(self, image, output, **kwargs):
        self.calls.append(("extract", str(output), kwargs))
        if self.error:
            raise self.error
        return [str(Path(output) / "capture-unit")]


class RulesTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(
            dir=ROOT / ".tools", prefix="bench-unit-"
        )
        self.addCleanup(self.temp.cleanup)
        self.p = profile(self.temp.name)

    def test_profile_requires_explicit_pinned_inputs_and_resolves_relative_paths(self):
        data = dataclasses.asdict(self.p)
        data.pop("path")
        data = {k: str(v) if isinstance(v, Path) else v for k, v in data.items()}
        data.update(version=1, known_good="good.bin")
        write_json(self.p.path, data)
        self.assertEqual(Profile.load(self.p.path).known_good, self.p.known_good)
        for field, value in [
            ("known_good_sha256", ""),
            ("host", "PLACEHOLDER"),
            ("retries", 0),
            ("build_timeout", 0),
            ("connect_timeout", float("inf")),
        ]:
            bad = dict(data)
            bad[field] = value
            self.p.path.write_text(json.dumps(bad))
            with self.assertRaises((BenchError, ValueError)):
                Profile.load(self.p.path)

    def test_every_protected_region_refuses_unless_forced_and_size_always_refuses(self):
        original = self.p.known_good_bytes()
        for start, end in BOOT_REGIONS:
            image = bytearray(original)
            image[start] = 0
            with self.subTest(region=start), self.assertRaises(BenchError):
                check_image(image, original)
            self.assertEqual(len(check_image(image, original, True)), 1)
        image = bytearray(original)
        image[0x560000] = 0
        self.assertEqual(check_image(image, original), [])
        with self.assertRaises(BenchError):
            check_image(image[:-1], original, True)

    def test_pinned_backup_is_never_silently_replaced(self):
        self.p.known_good.write_bytes(b"changed")
        with self.assertRaises(BenchError):
            self.p.known_good_bytes()

    def test_generation_one_never_recycles_journal_or_release_bank(self):
        good = self.p.known_good_bytes()
        self.assertTrue(generation_one_available(good))
        changed = bytearray(good)
        changed[0x540000] = 0
        self.assertFalse(generation_one_available(changed))
        for bank in (0x550000, 0x6A0000):
            changed = bytearray(good)
            changed[bank : bank + 4] = b"FP2R"
            self.assertFalse(generation_one_available(changed))

    def test_dry_runs_never_read_keys_or_construct_live_adapters(self):
        data = dataclasses.asdict(self.p)
        data.pop("path")
        data["version"] = 1
        write_json(
            self.p.path,
            {k: str(v) if isinstance(v, Path) else v for k, v in data.items()},
        )
        parser = argparse.ArgumentParser()
        sub = parser.add_subparsers(dest="command")
        cli.add_parser(sub)
        cases = [
            ["status"],
            ["flash", "absent.bin"],
            ["restore"],
            ["release", "--generation", "1"],
            ["timing", "--generation", "1"],
            ["capture", "start", "--session", "absent.json"],
            ["capture", "collect", "--session", "absent.json"],
            ["soak", "--duration", "3600"],
            ["known-good"],
            ["sleep-session", "--minutes", "1"],
            [
                "sleep-session",
                "--seated-desk",
                "--pair-on-trigger",
                str(self.p.path.with_suffix(".cue")),
            ],
            [
                "sleep-session",
                "--use-installed",
                "--seated-desk",
                "--pair-on-trigger",
                str(self.p.path.with_suffix(".cue")),
            ],
            ["sleep-session", "--empty-room-check"],
            ["sleep-session", "--empty-room-check", "--minutes", "10", "--seated-desk"],
        ]
        for case in cases:
            args = parser.parse_args(
                ["bench", "--device", str(self.p.path), *case, "--dry-run"]
            )
            out = io.StringIO()
            with (
                self.subTest(case=case),
                patch("tools.bench.cli.execute", side_effect=AssertionError("live")),
                patch(
                    "tools.bench.transports.load_key", side_effect=AssertionError("key")
                ),
                contextlib.redirect_stdout(out),
                contextlib.redirect_stderr(io.StringIO()),
            ):
                self.assertEqual(cli.main(args), 0)
            self.assertTrue(json.loads(out.getvalue())["dry_run"])
        self.assertFalse(self.p.secrets_file.exists())

    def test_duration_is_finite_and_bounded(self):
        for value in ("0", "-1", "nan", "inf", "604801"):
            with self.assertRaises(argparse.ArgumentTypeError):
                cli.duration(value)
        self.assertEqual(cli.duration("3600"), 3600)

    def test_named_contract_decodes_only_complete_current_snapshots(self):
        d = Decoder()
        snapshot(d, missing=20)
        snapshot(d, sequence=3)
        self.assertEqual(len(d.samples), 0)
        snapshot(d)
        snapshot(d)
        self.assertEqual(len(d.samples), 1)
        self.assertEqual(d.samples[0]["condition"], 1234)
        snapshot(d, frame=20)
        snapshot(d, frame=30, total=50000000)
        report = timing_report(d)
        self.assertFalse(report["budget_passed"])
        self.assertTrue(report["caps_passed"])
        self.assertEqual(report["stages"]["total"]["max_ms"], 50000000 / 600000)
        self.assertEqual(report["points"][0]["dynamic"], 2)
        self.assertNotIn("range_fft_max", report["stages"])
        self.assertIn("range_fft_max", timing_report(d, adc=True)["stages"])

    def test_rate_distinguishes_wrap_restart_and_nonadvancement(self):
        self.assertTrue(
            frame_rate([{"t": 0, "frames": 10}, {"t": 2, "frames": 30}], 10, 0.25)[
                "passed"
            ]
        )
        self.assertTrue(
            frame_rate(
                [{"t": 0, "frames": 0xFFFFFFF8}, {"t": 2, "frames": 12}], 10, 0.25
            )["passed"]
        )
        self.assertFalse(
            frame_rate([{"t": 0, "frames": 10}, {"t": 2, "frames": 10}], 10, 0.25)[
                "passed"
            ]
        )
        with self.assertRaises(BenchError):
            frame_rate([{"t": 0, "frames": 100}, {"t": 2, "frames": 10}], 10, 0.25)
        with self.assertRaises(BenchError):
            frame_rate([], 10, 0.25)

    def test_recorded_normal_status_window_exposes_startup_not_a_rate_regression(self):
        # Actual generation5 status replies; timestamps relative to its first.
        samples = [
            dict(t=t, frames=f)
            for t, f in (
                (0, 0),
                (1.011860542, 4),
                (2.047137834, 14),
                (3.070126875, 24),
                (4.093775042, 34),
                (5.117029917, 44),
            )
        ]
        self.assertFalse(frame_rate(samples, 10, 0.05)["passed"])
        corrected = frame_rate(samples, 10, 0.05, startup=True)
        self.assertTrue(corrected["passed"])
        self.assertEqual(corrected["discarded_startup_observations"], 1)
        self.assertLess(corrected["seconds"], 5)  # Runner must demand a longer window.
        self.assertAlmostEqual(corrected["observed_fps"], 9.7438, places=3)
        stalled = frame_rate(
            [dict(t=i * 1.1, frames=0) for i in range(6)], 1000 / 70, 0.02, startup=True
        )
        self.assertFalse(stalled["passed"])
        self.assertFalse(stalled["startup_ready"])
        self.assertIsNone(stalled["observed_fps"])

    def test_generation11_jitter_is_running_and_fast_rate_is_not_startup_failure(self):
        samples = [
            dict(t=t, frames=f)
            for t, f in (
                (1127343.576658666, 298),
                (1127346.600296625, 341),
                (1127349.8774765, 385),
                (1127353.180241083, 432),
                (1127356.8003825, 480),
                (1127360.128498125, 530),
            )
        ]
        rate = frame_rate(samples, 1000 / 70, 0.02, startup=True)
        self.assertTrue(rate["startup_ready"])
        self.assertTrue(rate["passed"])
        self.assertEqual(rate["discarded_startup_observations"], 0)
        fast = frame_rate(
            [dict(t=i, frames=20 * i) for i in range(6)], 1000 / 70, 0.02, startup=True
        )
        self.assertTrue(fast["startup_ready"])
        self.assertFalse(fast["passed"])
        self.assertTrue(
            frame_rate(
                [dict(t=i, frames=round(14.555 * i)) for i in range(6)], 1000 / 70, 0.02
            )["passed"]
        )

    def test_trial_rate_excludes_partial_startup_but_keeps_later_slowdowns(self):
        samples = [dict(t=t, frames=frames) for t, frames in enumerate((0, 3, 13, 23))]
        rate = frame_rate(samples, 10, 0.05, startup=True)
        self.assertTrue(rate["passed"])
        self.assertEqual(rate["observed_fps"], 10)
        self.assertEqual(
            (rate["seconds"], rate["observations"], rate["advancing_frames"]),
            (2, 3, 20),
        )
        self.assertEqual(rate["discarded_startup_observations"], 1)
        self.assertFalse(frame_rate(samples, 10, 0.05)["passed"])
        short = frame_rate(samples[:-1], 10, 0.05, startup=True)
        self.assertFalse(short["startup_ready"])
        self.assertFalse(short["passed"])
        self.assertIsNone(short["observed_fps"])
        stalled = samples + [dict(t=t, frames=23) for t in (4, 5, 6)]
        self.assertFalse(frame_rate(stalled, 10, 0.05, startup=True)["passed"])
        wrap = [dict(t=t, frames=n) for t, n in enumerate((0xFFFFFFF8, 2, 12))]
        self.assertTrue(frame_rate(wrap, 10, 0.05, startup=True)["passed"])


class StepTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.temp = tempfile.TemporaryDirectory(
            dir=ROOT / ".tools", prefix="bench-steps-"
        )
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.p = profile(self.root)
        self.d = Decoder()
        self.api = FakeAPI(self.d)
        self.prog = FakeProgrammer()
        self.art = FakeArtifacts(self.p)
        self.prog.current = 11
        self.api.programmer = self.prog
        self.steps = []
        self.runner = Runner(
            self.p, self.api, self.prog, self.art, self.steps.append, self.d
        )

    async def test_timing_rejects_a_healthy_prefix_followed_by_a_telemetry_blackout(
        self,
    ):
        self.runner.release = AsyncMock(
            return_value=dict(previous_scene=3, scene=3, previous_override=None)
        )

        async def stopped_observation(seconds):
            for i in range(3):
                snapshot(self.d, frame=10 + i * 100, stamp=i * 10)
                self.d.ingest(
                    dict(kind="log", t=i * 10, message=f"bench 56={100 + i * 100:08x}")
                )
            return dict(ended_at=60)

        self.api.observe = stopped_observation
        result = await self.runner.timing(self.root, 13, 60)
        self.assertTrue(result["timing"]["frame_rate"]["passed"])
        self.assertFalse(result["timing"]["telemetry_fresh"])
        self.assertEqual(result["timing"]["telemetry_tail_age_seconds"], 40)

    async def test_soak_keeps_full_window_on_missing_query_and_requires_fresh_mode_proof(
        self,
    ):
        from tests.bench.test_bench_modes import snapshot as mode_snapshot

        async def missing_scene(value=None):
            raise BenchError(
                "timeout waiting for fresh scene readback (attempt 3/3)", 4
            )

        self.api.scene = missing_scene

        async def live_observe(seconds, **kwargs):
            self.api.calls.append(("observe", seconds))
            for i in range(3):
                mode_snapshot(self.d, "sleep", 10 + 10 * i)
            return dict(entities=[], requested_seconds=seconds)

        self.api.observe = live_observe
        live = await self.runner.soak(180, "sleep")
        self.assertTrue(live["mode_verified"])
        self.assertEqual(live["mode_verification_method"], "fresh_dsp_frames")
        self.assertIn(("observe", 180), self.api.calls)

        async def silent(seconds, **kwargs):
            return dict(entities=[], requested_seconds=seconds)

        self.api.observe = silent
        absent = await self.runner.soak(180, "sleep")
        self.assertFalse(absent["gate_passed"])
        self.assertEqual(absent["failure_exit"], 4)

    async def test_release_success_validates_confirmation_and_frame_rate(self):
        result = await self.runner.release(self.root, 12)
        self.assertTrue(result["confirmed"])
        self.assertTrue(result["frame_rate"]["passed"])
        self.assertEqual(self.api.calls[-1], ("health-window", 12, 60))
        self.assertEqual([x[0] for x in self.prog.calls], ["read"])

    async def test_release_accepts_recorded_trial_startup_counts(self):
        async def trial(generation, previous):
            for t, frames in enumerate((0, 3, 12, 22)):
                command = 2 if frames == 22 else 1
                self.d.ingest(
                    dict(
                        kind="log",
                        t=t,
                        message=f"Release reply: command={command} generation={generation} frames={frames}",
                    )
                )

        self.api.trial = trial
        result = await self.runner.release(self.root, 12)
        self.assertTrue(result["confirmed"])
        self.assertEqual(result["frame_rate"]["observed_fps"], 10)

    async def test_post_confirmation_slow_rate_fails_after_successful_trial(self):
        async def slow(generation, seconds=5):
            for i in range(6):
                self.d.ingest(
                    dict(
                        kind="log",
                        t=10 + i,
                        message=f"Release reply: command=1 generation={generation} frames={22 + 5 * i}",
                    )
                )

        self.api.health_window = slow
        with self.assertRaisesRegex(BenchError, "outside profile tolerance"):
            await self.runner.release(self.root, 12)

    async def test_upload_retry_then_loader_recovery_success(self):
        self.api.upload_errors = [BenchError("unit timeout", 4)]
        result = await self.runner.release(self.root, 12)
        self.assertFalse(result["restored_known_good"])
        self.assertEqual(self.api.calls.count("probe"), 3)
        self.assertEqual(
            [x for x in self.api.calls if isinstance(x, tuple) and x[0] == "upload"],
            [("upload", 12), ("upload", 12)],
        )

    async def test_failed_probe_restores_once_and_restarts_generation_one(self):
        self.api.upload_errors = [BenchError("unit upload")]
        self.api.probe_errors = [BenchError("unit loader timeout", 4)]
        self.api.upload_errors = []
        result = await self.runner.release(self.root)
        self.assertTrue(result["restored_known_good"])
        self.assertEqual(result["generation"], 1)
        self.assertEqual(self.api.calls.count("probe"), 2)
        self.assertEqual(self.api.calls[-1], ("health-window", 1, 60))
        self.assertEqual([x[0] for x in self.prog.calls], ["read", "write"])
        self.assertIn(("hold", True), self.api.calls)
        self.assertIn(("hold", False), self.api.calls)

    async def test_restore_with_used_journal_chooses_next_instead_of_recycling(self):
        image = bytearray(self.p.known_good_bytes())
        image[0x540000] = 0
        self.p.known_good.write_bytes(image)
        self.runner.profile = dataclasses.replace(
            self.p, known_good_sha256=hashlib.sha256(image).hexdigest()
        )
        self.api.probe_errors = [BenchError("unit probe")]
        result = await self.runner.release(self.root)
        self.assertEqual(result["generation"], 2)
        self.assertEqual([x[0] for x in self.prog.calls], ["read", "write"])

    async def test_bounded_retry_exhaustion_never_starts_trial(self):
        self.api.upload_errors = [BenchError("unit")] * 2
        with self.assertRaisesRegex(BenchError, "retry limit"):
            await self.runner.release(self.root, 12)
        self.assertFalse(
            any(isinstance(x, tuple) and x[0] == "trial" for x in self.api.calls)
        )

    async def test_failed_preflight_never_builds_or_opens_device(self):
        from tools.bench.preflight import vendor_bundle_bytes

        missing = dataclasses.replace(
            self.p, application_bundle=None, vendor_bundle=self.root / "absent.bundle"
        )
        with self.assertRaisesRegex(
            BenchError, r"profile.vendor_bundle.*vendor-bundle"
        ):
            vendor_bundle_bytes(missing)
        self.art.preflight = AsyncMock(
            side_effect=BenchError("profile.vendor_bundle absent", 2)
        )
        with self.assertRaisesRegex(BenchError, "vendor_bundle"):
            await self.runner.release(self.root, 12)
        self.assertEqual(self.api.calls, [])
        self.assertEqual(self.prog.calls, [])
        self.assertEqual(self.art.calls, [])

    async def test_recover_before_upload_enters_loader_before_first_upload(self):
        self.runner.profile = dataclasses.replace(self.p, recover_before_upload=True)
        self.prog.current = 0
        result = await self.runner.release(self.root, 1)
        self.assertTrue(result["confirmed"])
        self.assertLess(
            self.api.calls.index("probe"), self.api.calls.index(("upload", 1))
        )

    async def test_adopted_image_mismatch_still_restores_and_never_replays(self):
        session = self.root / "session.json"
        state = dict(
            version=1,
            device=self.p.fingerprint(),
            known_good_sha256=self.p.known_good_sha256,
            phase="capturing_external",
            adopted=True,
            normal_mstr_sha256="unit",
            output=str(self.root / "capture"),
        )
        (self.root / "capture").mkdir()
        write_json(session, state)
        with patch(
            "tools.bench.capture.validate_readback",
            side_effect=BenchError("unit wrong image", 5),
        ):
            with self.assertRaisesRegex(BenchError, "wrong image"):
                await self.runner.capture_collect(session)
        self.assertEqual(self.prog.calls[-1], ("write", str(self.p.known_good)))
        self.assertEqual(self.api.calls[-1], "reset-context")
        self.assertEqual(json.loads(session.read_text())["phase"], "restored")
        self.assertEqual(self.art.calls, [])
        calls = len(self.prog.calls)
        with self.assertRaisesRegex(BenchError, "did not match"):
            await self.runner.capture_collect(session)
        self.assertEqual(len(self.prog.calls), calls)

    async def test_unmatched_confirmation_or_wrong_rate_fails(self):
        self.api.trial = AsyncMock()
        with self.assertRaisesRegex(BenchError, "confirmation reply"):
            await self.runner.release(self.root, 12)

    async def test_refused_flash_has_no_api_or_programmer_calls(self):
        image = bytearray(self.p.known_good_bytes())
        image[0] = 0
        bad = self.root / "bad.bin"
        bad.write_bytes(image)
        with self.assertRaises(BenchError):
            await self.runner.flash(bad)
        self.assertEqual(self.api.calls, [])
        self.assertEqual(self.prog.calls, [])

    async def test_accepted_image_is_frozen_before_reset(self):
        self.runner.scratch = self.root / "frozen"
        candidate = self.root / "candidate.bin"
        candidate.write_bytes(self.p.known_good_bytes())
        hold = self.api.hold

        async def change_input(held):
            await hold(held)
            if held:
                candidate.write_bytes(b"changed after preflight")

        self.api.hold = change_input
        result = await self.runner.flash(candidate)
        programmed = Path(self.prog.calls[0][1])
        self.assertNotEqual(programmed, candidate)
        self.assertEqual(programmed.stat().st_size, FLASH_BYTES)
        self.assertEqual(result["image_sha256"], self.p.known_good_sha256)
        self.assertEqual(programmed.stat().st_mode & 0o777, 0o600)

    async def test_restore_cannot_accept_even_noncritical_candidate_differences(self):
        candidate = self.root / "changed.bin"
        changed = bytearray(self.p.known_good_bytes())
        changed[0x560000] = 0
        candidate.write_bytes(changed)
        with self.assertRaisesRegex(BenchError, "restore bytes differ"):
            await self.runner.flash(candidate, restored=True)
        self.assertEqual(self.api.calls, [])
        self.assertEqual(self.prog.calls, [])

    async def test_programmer_failure_leaves_reset_held(self):
        self.prog.error = BenchError("unit verify failed")
        with self.assertRaises(BenchError):
            await self.runner.restore()
        self.assertIn(("hold", True), self.api.calls)
        self.assertNotIn(("hold", False), self.api.calls)

    async def test_capture_checkpoint_collect_restores_before_extraction_and_retries_offline(
        self,
    ):
        session = self.root / "session.json"
        await self.runner.capture_start(self.root / "capture", session, 1)
        self.art.error = BenchError("unit replay mismatch")
        with self.assertRaises(BenchError):
            await self.runner.capture_collect(session)
        state = json.loads(session.read_text())
        self.assertEqual(state["phase"], "restored")
        self.assertEqual(len([x for x in self.prog.calls if x[0] == "read"]), 1)
        count = len(self.prog.calls)
        self.api.calls.clear()
        self.art.error = None
        result = await self.runner.capture_collect(session, allow_incomplete=True)
        self.assertTrue(result["replay_verified"])
        self.assertEqual(len(self.prog.calls), count)
        self.assertEqual(self.api.calls, [])
        self.assertEqual(json.loads(session.read_text())["extractions"], 2)

    async def test_capture_read_failure_still_restores_and_releases(self):
        session = self.root / "session.json"
        await self.runner.capture_start(self.root / "capture", session, 1)
        self.prog.read_error = BenchError("unit read failed")
        with self.assertRaisesRegex(BenchError, "read failed"):
            await self.runner.capture_collect(session)
        self.assertEqual(self.prog.calls[-1], ("write", str(self.p.known_good)))
        self.assertIn(("hold", False), self.api.calls)
        self.assertEqual(self.api.calls[-1], "reset-context")

    async def test_checkpoint_failure_after_hold_still_restores(self):
        session = self.root / "session.json"
        await self.runner.capture_start(self.root / "capture", session, 1)
        real_write = write_json

        def fail_collect(path, state):
            if state["phase"] == "collecting_reset_held":
                raise OSError("unit checkpoint disk failure")
            real_write(path, state)

        with patch("tools.bench.runner.write_json", side_effect=fail_collect):
            with self.assertRaisesRegex(OSError, "checkpoint"):
                await self.runner.capture_collect(session)
        self.assertEqual(self.prog.calls[-1], ("write", str(self.p.known_good)))
        self.assertEqual(self.api.calls[-1], "reset-context")
        self.assertEqual(json.loads(session.read_text())["phase"], "restored")

    async def test_capture_restore_failure_preserves_dump_and_held_checkpoint(self):
        session = self.root / "session.json"
        await self.runner.capture_start(self.root / "capture", session, 1)
        self.prog.error = BenchError("unit restore failed")
        with self.assertRaises(BenchError):
            await self.runner.capture_collect(session)
        state = json.loads(session.read_text())
        self.assertEqual(state["phase"], "restore_failed_reset_held")
        self.assertTrue((Path(state["output"]) / "collected.bin").exists())

    async def test_capture_session_device_or_digest_mismatch_refuses_all_effects(self):
        session = self.root / "session.json"
        write_json(session, dict(version=1, device="another"))
        with self.assertRaises(BenchError):
            await self.runner.capture_collect(session)
        self.assertEqual(self.api.calls, [])
        self.assertEqual(self.prog.calls, [])

    async def test_flashrom_uses_explicit_verify_and_propagates_exit(self):
        process = AsyncMock()
        adapter = Flashrom(self.p, process)
        await adapter.write_verified(self.p.known_good)
        calls = [call.args[0] for call in process.call_args_list]
        self.assertEqual(calls[0][-2], "-w")
        self.assertEqual(calls[1][-2], "-v")
        self.assertIn("serprog:dev=/not-a-device,spispeed=4M", calls[0])
        process.side_effect = BenchError("unit subprocess failure")
        with self.assertRaises(BenchError):
            await adapter.write_verified(self.p.known_good)

    async def test_process_timeout_kills_local_child(self):
        with self.assertRaisesRegex(BenchError, "exceeded") as caught:
            await Process(self.root / "logs")(
                [sys.executable, "-c", "import time;time.sleep(60)"], 0.02
            )
        self.assertEqual(caught.exception.code, 4)

    async def test_mode_readback_failure_restores_prior_retained_scene(self):
        async def wrong(value=None):
            self.api.calls.append(("scene", value))
            return 3

        self.api.scene = wrong
        with self.assertRaisesRegex(BenchError, "scene was not verified"):
            await self.runner.release(self.root, 12, app="fall")
        self.assertIn(("scene", 8), self.api.calls)
        self.assertEqual(self.api.calls[-1], ("scene", 3))
        self.assertEqual([x[0] for x in self.prog.calls], ["read"])

    async def test_sleep_post_confirmation_rate_uses_the_sleep_waveform(self):
        async def sleep_health(generation, seconds=5):
            for i in range(6):
                self.d.ingest(
                    dict(
                        kind="log",
                        t=10 + i * seconds / 5,
                        message=f"Release reply: command=1 generation={generation} frames={32 + round(i * seconds / 5 * 1000 / 70)}",
                    )
                )
            return "request_radar_release_status"

        self.api.health_window = sleep_health
        result = await self.runner.release(self.root, 12, app="sleep")
        self.assertTrue(result["frame_rate"]["passed"])
        self.assertEqual(result["frame_rate"]["expected_fps"], 1000 / 70)
        self.assertEqual(result["scene"], 9)
        self.assertEqual(self.art.calls[0][1]["app"], "sleep")

    async def test_timing_cumulative_failure_restores_prior_mode(self):
        from tests.bench.test_bench_modes import snapshot as mode_snapshot

        async def samples(seconds):
            for i in range(4):
                frame = 200 + i * 20
                mode_snapshot(self.d, "fall", frame, overruns=1)
                self.d.ingest(
                    dict(kind="log", t=frame / 10, message=f"bench 56={frame:08x}")
                )

        self.api.observe = samples
        result = await self.runner.timing(self.root, 12, 60, app="fall")
        self.assertFalse(result["timing"]["budget_passed"])
        self.assertTrue(result["restored_previous_scene"])
        self.assertEqual(self.api.calls[-1], ("scene", 3))

    async def test_sleep_can_remain_for_observation_on_margin_only_failure(self):
        from tests.bench.test_bench_modes import snapshot as mode_snapshot

        async def samples(seconds):
            for i in range(4):
                frame = 200 + i * 30
                mode_snapshot(self.d, "sleep", frame, total=24000000, longest=29780052)
                self.d.ingest(
                    dict(kind="log", t=frame * 0.07, message=f"bench 56={frame:08x}")
                )

        self.api.observe = samples
        result = await self.runner.timing(
            self.root, 12, 60, app="sleep", keep_on_margin_failure=True
        )
        self.assertTrue(result["timing"]["budget_passed"])
        self.assertFalse(result["timing"]["margin_passed"])
        self.assertTrue(result["retained_on_margin_failure"])
        self.assertEqual(self.api.current_scene, 9)
        self.assertNotIn("restored_previous_scene", result)

        # The option must not retain an app with a missed hard deadline.
        async def too_slow(seconds):
            for i in range(4):
                frame = 400 + i * 30
                mode_snapshot(self.d, "sleep", frame, total=39000000, longest=39000000)
                self.d.ingest(
                    dict(kind="log", t=frame * 0.07, message=f"bench 56={frame:08x}")
                )

        self.api.current_scene = 3
        self.api.observe = too_slow
        result = await self.runner.timing(
            self.root,
            13,
            60,
            app="sleep",
            keep_on_margin_failure=True,
            keep_for_diagnostics=True,
        )
        self.assertTrue(result["restored_previous_scene"])
        self.assertEqual(self.api.current_scene, 3)

    async def test_generation13_cap_failure_restore_is_explicit_and_diagnostics_can_retain(
        self,
    ):
        from tests.bench.test_bench_modes import snapshot as mode_snapshot

        self.runner.release = AsyncMock(
            side_effect=lambda *a, **k: dict(
                previous_scene=None, scene=9, previous_override=True
            )
        )
        self.runner.restore = AsyncMock()

        async def samples(seconds, **kwargs):
            for i in range(4):
                frame = 200 + i * 30
                mode_snapshot(
                    self.d,
                    "sleep",
                    frame,
                    total=29561415,
                    longest=33248565,
                    budget_exhausted=1,
                )
                self.d.ingest(
                    dict(kind="log", t=frame * 0.07, message=f"bench 56={frame:08x}")
                )

        self.api.observe = samples
        restored = await self.runner.timing(
            self.root, 13, 90, app="sleep", keep_on_margin_failure=True
        )
        self.assertTrue(restored["timing"]["budget_passed"])
        self.assertFalse(restored["timing"]["caps_passed"])
        self.assertTrue(restored["restored_known_good_on_failure"])
        self.assertFalse(restored["application_retained"])
        retained = await self.runner.timing(
            self.root, 14, 90, app="sleep", keep_for_diagnostics=True
        )
        self.assertTrue(retained["retained_for_diagnostics"])
        self.assertTrue(retained["application_retained"])
        self.runner.restore.assert_awaited_once()
        self.api.current_scene = 3
        wrong = await self.runner.soak(180, "sleep")
        self.assertFalse(wrong["mode_verified"])
        self.assertIn("observed scene 3", wrong["mode_failure"])

    async def test_sleep_seated_setup_uses_fixed_acknowledged_values_and_no_learning(
        self,
    ):
        from tools.bench.reports import ATTRIBUTES

        async def health(*args, **kwargs):
            self.d.health.extend(
                dict(t=t, command=1, generation=12, frames=frames)
                for t, frames in (
                    (1, 14),
                    (13, 185),
                    (25, 357),
                    (37, 528),
                    (49, 700),
                    (61, 871),
                )
            )
            return "test"

        self.api.health_window = health
        result = await self.runner.release(self.root, 12, app="sleep", seated_desk=True)
        settings = [
            c[1] for c in self.api.calls if isinstance(c, tuple) and c[0] == "setting"
        ]
        self.assertEqual(
            settings,
            [
                ATTRIBUTES["FP2_ATTR_" + n]
                for n in (
                    "INSTALLATION_ORIENTATION",
                    "SENSOR_ORIENTATION",
                    "INSTALLATION_ANGLE",
                    "SLEEP_ZONE_MOUNT",
                    "SLEEP_ZONE_SIZE",
                    "ROOM_PLACEMENT",
                    "TARGETS_ENABLED",
                )
            ],
        )
        self.assertNotIn(0x113, settings)
        self.assertEqual(len(result["settings"]), 8)
        self.assertTrue(
            all(
                x["status"] == "acknowledged" and x["health"]["health_samples"]
                for x in result["settings"]
            )
        )
        self.assertTrue(self.api.desk)
        with self.assertRaisesRegex(BenchError, "requires --app sleep"):
            await self.runner.release(self.root, 13, app="fall", seated_desk=True)

    async def test_sleep_stall_is_diagnosed_before_seated_writes_and_then_restores_scene(
        self,
    ):
        async def stalled(generation, seconds=5):
            self.d.sleep_sensor = dict(
                step=7, rf=7, dpm=8, hwa_control=0, soc_hwa=0, t=25
            )
            self.d.health.extend(
                dict(t=10 + seconds * i / 5, command=1, generation=generation, frames=0)
                for i in range(6)
            )
            return "request_radar_release_status"

        self.api.health_window = stalled
        with self.assertRaises(BenchError) as caught:
            await self.runner.release(self.root, 12, app="sleep", seated_desk=True)
        self.assertEqual(caught.exception.details["phase"], "before_settings")
        self.assertFalse(caught.exception.details["frame_rate"]["startup_ready"])
        self.assertEqual(caught.exception.details["sleep_sensor"]["soc_hwa"], 0)
        self.assertFalse(
            any(isinstance(c, tuple) and c[0] == "setting" for c in self.api.calls)
        )
        self.assertEqual(self.api.current_scene, 3)

    async def test_sleep_without_desk_flag_disables_old_ram_override_and_sends_no_settings(
        self,
    ):
        self.api.services = {"configure_sleep_desk": object()}
        self.api.desk = True
        result = await self.runner.release(self.root, 12, app="sleep")
        self.assertEqual(result["settings"], [])
        self.assertFalse(self.api.desk)
        self.assertIn(("desk", False), self.api.calls)
        self.assertFalse(
            any(isinstance(c, tuple) and c[0] == "setting" for c in self.api.calls)
        )

    async def test_timeout_keeps_completed_phases_and_failed_write_before_recovery(
        self,
    ):
        async def fail(attribute):
            if attribute == 0x143:
                raise BenchError("timeout waiting for sleep setting acknowledgement", 4)
            return dict(attribute=attribute, status=0, t=0)

        self.api.sleep_setting = fail
        with self.assertRaises(BenchError) as caught:
            await self.runner.release(self.root, 12, app="sleep", seated_desk=True)
        details = caught.exception.details
        self.assertEqual(details["phase"], "setting_sensor_orientation")
        self.assertTrue(
            next(
                x
                for x in details["phases"]
                if x["phase"] == "before_settings" and x["status"] == "passed"
            )["frame_rate"]["passed"]
        )
        saved = json.loads((self.root / "release-phases.json").read_text())
        self.assertEqual(saved["settings"][-1]["name"], "SENSOR_ORIENTATION")
        self.assertEqual(saved["settings"][-1]["status"], "pending")
        self.assertEqual(self.api.current_scene, 3)
        self.assertFalse(self.api.desk)

    async def test_transport_timeout_after_settings_keeps_startup_and_ack_health(self):
        ordinary = self.api.health_window
        windows = 0

        async def health(generation, seconds=5):
            nonlocal windows
            if seconds:
                windows += 1
            if windows == 2:
                self.d.health.extend(
                    dict(t=t, command=1, generation=generation, frames=f)
                    for t, f in (
                        (0, 239),
                        (3.037, 284),
                        (6.053, 327),
                        (9.074, 370),
                        (12.089, 413),
                    )
                )
                raise BenchError(
                    "timeout waiting for post-confirmation release status", 4
                )
            return await ordinary(generation, seconds)

        self.api.health_window = health
        with self.assertRaises(BenchError) as caught:
            await self.runner.release(self.root, 12, app="sleep", seated_desk=True)
        self.assertEqual(caught.exception.details["phase"], "after_settings")
        self.assertEqual(len(caught.exception.details["settings"]), 8)
        self.assertTrue(caught.exception.details["frame_rate"]["passed"])
        self.assertFalse(caught.exception.details["frame_rate"]["window_complete"])
        saved = json.loads((self.root / "release-phases.json").read_text())
        self.assertEqual(saved["phases"][-1]["phase"], "after_settings")
        self.assertEqual(saved["phases"][-1]["status"], "failed")
        self.assertTrue(
            any(
                x.get("frame_rate", {}).get("passed")
                for x in saved["phases"]
                if x.get("frame_rate")
            )
        )

    async def test_failed_sleep_setup_restores_mode_and_ram_override(self):
        self.api.current_scene = 7

        async def reject(attribute):
            raise BenchError("setting refused", 5)

        self.api.sleep_setting = reject
        with self.assertRaisesRegex(BenchError, "setting refused"):
            await self.runner.release(self.root, 12, app="sleep", seated_desk=True)
        self.assertEqual(self.api.current_scene, 7)
        self.assertFalse(self.api.desk)

    async def test_release_can_start_in_loader_without_inventing_a_prior_scene(self):
        ordinary = self.api.scene
        first = True

        async def scene(value=None):
            nonlocal first
            if first:
                first = False
                raise BenchError("ESP32 rejected scene request", 5)
            return await ordinary(value)

        self.api.scene = scene
        result = await self.runner.release(self.root, 12)
        self.assertIsNone(result["previous_scene"])
        self.assertIn("probe", self.api.calls)
        self.assertTrue(result["confirmed"])

    async def test_leaving_sleep_clears_its_persistent_enable_before_fall(self):
        self.api.current_scene = 9
        result = await self.runner.release(self.root, 12, app="fall")
        writes = [
            call
            for call in self.api.calls
            if isinstance(call, tuple) and call[0] == "scene" and call[1] is not None
        ]
        self.assertEqual(writes, [("scene", 3), ("scene", 8)])
        self.assertEqual(result["scene"], 8)

    async def test_normal_release_preserves_existing_normal_scene_variant(self):
        self.api.current_scene = 7
        result = await self.runner.release(self.root, 12)
        self.assertEqual(result["scene"], 7)
        self.assertFalse(
            any(
                isinstance(call, tuple) and call[0] == "scene" and call[1] is not None
                for call in self.api.calls
            )
        )


class ClientFixture:
    def __init__(self, *args, **kwargs):
        self.log_callback = None
        self.state_callback = None
        self.no_reply = False
        self.calls = []

    async def connect(self, **kwargs):
        pass

    async def device_info(self):
        return types.SimpleNamespace(
            name="unit", mac_address="unit", esphome_version="fixture"
        )

    async def list_entities_services(self):
        return [
            types.SimpleNamespace(
                key=1, name="Radar upload result", object_id="radar_upload_result"
            )
        ], [
            types.SimpleNamespace(name=n)
            for n in ("hold_radar_reset", "open_radar_recovery", "upload_radar_release")
        ]

    def subscribe_states(self, callback):
        self.state_callback = callback

    def subscribe_logs(self, callback, **kwargs):
        self.log_callback = callback

    async def disconnect(self):
        pass

    async def execute_service(self, service, args):
        self.calls.append((service.name, args))
        if self.no_reply:
            return
        if service.name == "hold_radar_reset":
            text = (
                "Radar reset held: configured=1 level=0"
                if args["hold"]
                else "Radar reset released: level=1 restored=1"
            )
            self.log_callback(types.SimpleNamespace(message=text.encode()))
        elif service.name == "open_radar_recovery":
            self.state_callback(
                types.SimpleNamespace(key=1, state=f"{args['ticket']} 0 5 0 ok")
            )
        elif service.name == "upload_radar_release":
            import struct

            _, _, _, _, command, generation, value, ticket = struct.unpack_from(
                ">HBHBBIII", bytes.fromhex(args["payload_hex"])
            )
            offset = 512 if command == 1 else value + 512 if command == 2 else 1536
            self.state_callback(
                types.SimpleNamespace(
                    key=1, state=f"{ticket} {generation} {command} {offset} ok"
                )
            )


class AdapterTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.temp = tempfile.TemporaryDirectory(
            dir=ROOT / ".tools", prefix="bench-edge-"
        )
        self.addCleanup(self.temp.cleanup)
        self.p = profile(self.temp.name)
        self.events = []
        self.api = ESPHome(
            self.p,
            self.events.append,
            client_factory=ClientFixture,
            key_loader=lambda p: "unit-key-do-not-output",
        )
        await self.api.connect()
        self.addAsyncCleanup(self.api.close)

    async def test_recorded_old_generation_is_not_misreported_as_status_timeout(self):
        self.api.services["request_radar_release_status"] = object()

        async def action(name, args):
            self.api.emit(
                dict(
                    kind="log",
                    message="Release reply: command=1 generation=2 frames=537",
                )
            )

        self.api.action = action
        with self.assertRaisesRegex(
            BenchError, "running generation 2 differs from requested 3"
        ):
            await self.api.health_window(3, 0)
        self.assertEqual(len(self.api.last_health_requests), 1)

    async def test_trial_timeout_and_completed_rollback_both_abort_without_waiting(
        self,
    ):
        for line in (
            "Radar trial timed out, checking rollback",
            "Previous radar release is processing frames",
        ):

            async def action(name, args):
                self.api.emit(dict(kind="log", message=line))

            self.api.action = action
            with self.assertRaisesRegex(BenchError, "trial failed"):
                await self.api.trial(3, 2)

    async def test_trial_wait_is_capped_at_esp32_deadline_plus_delivery_allowance(self):
        self.api.action = AsyncMock()
        self.api.wait = AsyncMock()
        await self.api.trial(5, 2)
        self.assertEqual(self.api.wait.await_args.args[1], 35)
        self.assertIn("deadline30s", self.api.wait.await_args.args[2])

    async def test_recorded_sleep_missed_sixth_status_does_not_discard_healthy_window(
        self,
    ):
        # Generation8 real replies, relative times; the sixth request had no
        # reply, while the independent DSS counter reached734. No substitute
        # STATUS response is invented for that missing observation.
        rows = (
            (0, 239),
            (3.037149916, 284),
            (6.053285125, 327),
            (9.074107875, 370),
            (12.088559250, 413),
        )
        decoder = Decoder("sleep")
        self.api.sink = decoder.ingest
        self.api.services["request_radar_release_status"] = object()
        calls = []

        async def action(name, args):
            self.assertEqual(name, "request_radar_release_status")
            calls.append(args)
            if len(calls) <= len(rows):
                t, n = rows[len(calls) - 1]
                self.api.sink(
                    dict(
                        kind="log",
                        t=t,
                        message=f"Release reply: command=1 generation=8 frames={n}",
                    )
                )
                self.api.queue.put_nowait(
                    dict(
                        kind="log",
                        t=t,
                        message=f"Release reply: command=1 generation=8 frames={n}",
                    )
                )
            else:
                self.api.sink(dict(kind="log", t=35, message="bench 56=000002de"))

        self.api.action = action
        self.api.observe = AsyncMock()
        self.assertEqual(
            await self.api.health_window(8, 15), "request_radar_release_status"
        )
        self.assertEqual(len(calls), 8)
        rate = frame_rate(list(decoder.health), 1000 / 70, 0.02, startup=True)
        self.assertTrue(rate["passed"])
        self.assertGreater(rate["seconds"], 5)
        self.assertEqual(
            [x["status"] for x in self.api.last_health_requests[-3:]], ["timeout"] * 3
        )

    async def test_health_single_probe_retries_but_never_resets_or_confirms(self):
        self.api.services["request_radar_release_status"] = object()
        calls = []

        async def action(name, args):
            calls.append(name)
            if len(calls) == 2:
                self.api.queue.put_nowait(
                    dict(
                        kind="log",
                        t=1,
                        message="Release reply: command=1 generation=8 frames=500",
                    )
                )

        self.api.action = action
        await self.api.health_window(8, 0)
        self.assertEqual(calls, ["request_radar_release_status"] * 2)
        self.assertEqual(self.api.last_health_requests[-1]["frames"], 500)

    async def test_health_with_no_status_reply_is_bounded_and_fails(self):
        self.api.services["request_radar_release_status"] = object()
        self.api.action = AsyncMock()
        self.api.observe = AsyncMock()
        with self.assertRaises(BenchError) as caught:
            await self.api.health_window(8, 0)
        self.assertEqual(caught.exception.code, 4)
        self.assertEqual(self.api.action.await_count, 3)

    async def test_reset_acknowledgment_and_loader_probe_are_matched(self):
        await self.api.hold(True)
        await self.api.hold(False)
        await self.api.probe()
        self.assertEqual(len(self.api.client.calls), 3)

    async def test_missing_ack_has_bounded_timeout(self):
        self.api.client.no_reply = True
        with self.assertRaisesRegex(BenchError, "verified reset hold") as caught:
            await self.api.hold(True)
        self.assertEqual(caught.exception.code, 4)

    async def test_unknown_action_fails_closed(self):
        with self.assertRaisesRegex(BenchError, "lacks required action"):
            await self.api.action("unknown", {})

    async def test_key_material_is_not_emitted_from_logs_or_states(self):
        self.api.on_log(types.SimpleNamespace(message=b"unit-key-do-not-output"))
        self.api.on_state(types.SimpleNamespace(key=1, state="unit-key-do-not-output"))
        self.assertNotIn("unit-key-do-not-output", json.dumps(self.events))

    async def test_upload_reuses_resume_offsets_and_ticketed_acknowledgments(self):
        self.p.application_bundle.write_bytes(b"unit input")
        with patch(
            "tools.release.pack_radar_release.pack_release",
            return_value=types.SimpleNamespace(payload=b"x" * 1536),
        ):
            await self.api.upload(self.p.application_bundle, 12)
        import struct

        sent = [
            struct.unpack_from(">HBHBBIII", bytes.fromhex(args["payload_hex"]))
            for name, args in self.api.client.calls
            if name == "upload_radar_release"
        ]
        self.assertEqual([x[4] for x in sent], [1, 2, 2, 3])
        self.assertEqual([x[6] for x in sent if x[4] == 2], [512, 1024])
        self.assertEqual(len({x[-1] for x in sent}), 4)

    async def test_upload_ack_timeout_has_exactly_three_packet_attempts(self):
        self.p.application_bundle.write_bytes(b"unit input")
        self.api.client.no_reply = True
        with patch(
            "tools.release.pack_radar_release.pack_release",
            return_value=types.SimpleNamespace(payload=b"x" * 1536),
        ):
            with self.assertRaisesRegex(BenchError, "three attempts"):
                await self.api.upload(self.p.application_bundle, 12)
        self.assertEqual(len(self.api.client.calls), 3)

    async def test_recovery_waits_out_existing_upload_without_unbounded_sleep(self):
        self.api.clock = lambda: 20.0
        self.api.upload_touched = 0.0
        self.api.observe = AsyncMock()
        await self.api.probe()
        self.assertEqual(self.api.observe.await_args.args, (10.5,))

    async def test_log_write_failure_is_detected_without_losing_restore_ack(self):
        def full(event):
            raise OSError("unit log full")

        self.api.sink = full
        await self.api.hold(True)
        self.assertTrue(self.api.recording_error)
        with self.assertRaisesRegex(BenchError, "could not be persisted"):
            await self.api.observe(1)

    async def test_disconnect_and_overflow_are_failures_not_false_timeouts(self):
        await self.api.stopped(False)
        with self.assertRaisesRegex(BenchError, "disconnected"):
            await self.api.wait(lambda e: False, 0.1, "unit")
        self.api.overflow = True
        with self.assertRaisesRegex(BenchError, "overflow"):
            await self.api.observe(1)


class FirmwareBenchTests(unittest.TestCase):
    def test_instrumented_frame_matches_the_uninstrumented_frame(self):
        # The same dss_frame.c is built twice: with bench timing taps and without.
        fw = FirmwareSources(ROOT)
        with tempfile.TemporaryDirectory(
            dir=ROOT / ".tools", prefix="bench-diff-"
        ) as tmp:
            tmp = Path(tmp)
            plain = fw["dss_frame.c"].read_text()
            reference = tmp / "reference.c"
            reference.write_text(
                "#undef FP2_RADAR_BENCH\n"
                + plain.replace(
                    "fp2_dss_process_frame", "product_fp2_dss_process_frame"
                )
            )
            names = "dss_frame dss_angle dss_cfar dss_cube dss_direction dss_doppler dss_points dss_steering mailbox radar_antenna".split()
            command = [
                "cc",
                "-std=c11",
                "-O2",
                "-ffp-contract=off",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-pedantic",
                "-DFP2_RADAR_BENCH",
                "-DFP2_RADAR_BENCH_TEST_CLOCK",
                *fw.include_flags(),
                str(Path(__file__).parent / "dss_bench.c"),
                str(reference),
                *[str(fw / (name + ".c")) for name in names],
                "-lm",
                "-o",
                str(tmp / "diff"),
            ]
            subprocess.run(command, check=True, cwd=ROOT, timeout=60)
            result = subprocess.run(
                [tmp / "diff"], check=True, capture_output=True, text=True, timeout=180
            )
            self.assertIn("2000 full-frame differential cases", result.stdout)


class SceneClient(ClientFixture):
    scene = 7
    reject = False

    async def list_entities_services(self):
        entities, services = await super().list_entities_services()
        return entities, [*services, types.SimpleNamespace(name="request_radar_scene")]

    async def execute_service(self, service, args):
        if service.name != "request_radar_scene":
            return await super().execute_service(service, args)
        self.calls.append((service.name, args))
        if args["scene"] < 0:
            text = f"Radar scene reply: operation=4 value={self.scene}"
        else:
            if not self.reject:
                self.scene = args["scene"]
            text = f"Radar scene reply: operation=3 value={int(self.reject)}"
        self.log_callback(types.SimpleNamespace(message=text.encode()))


class SceneAdapterTests(unittest.IsolatedAsyncioTestCase):
    async def test_retained_mode_requires_ack_and_fresh_post_restart_readback(self):
        with tempfile.TemporaryDirectory(
            dir=ROOT / ".tools", prefix="scene-edge-"
        ) as name:
            api = ESPHome(
                profile(name),
                client_factory=SceneClient,
                key_loader=lambda p: "unit-key-do-not-output",
            )
            await api.connect()
            self.addAsyncCleanup(api.close)
            api.observe = AsyncMock()
            self.assertEqual(await api.scene(), 7)
            self.assertEqual(await api.scene(8), 8)
            api.observe.assert_awaited_once_with(5)
            api.client.reject = True
            with self.assertRaisesRegex(BenchError, "rejected retained scene"):
                await api.scene(9)
            with self.assertRaisesRegex(BenchError, "integer"):
                await api.scene(True)

    async def test_lost_scene_reads_retry_but_writes_do_not(self):
        class LostReads(SceneClient):
            reads = 0

            async def execute_service(self, service, args):
                if service.name == "request_radar_scene" and args["scene"] < 0:
                    self.reads += 1
                    if self.reads < 3:
                        return
                return await super().execute_service(service, args)

        with tempfile.TemporaryDirectory(
            dir=ROOT / ".tools", prefix="scene-retry-"
        ) as name:
            api = ESPHome(
                profile(name),
                client_factory=LostReads,
                key_loader=lambda p: "unit-key-do-not-output",
            )
            await api.connect()
            self.addAsyncCleanup(api.close)
            wait = api.wait

            async def short_wait(predicate, timeout, description):
                return await wait(predicate, 0.01, description)

            api.wait = short_wait
            self.assertEqual(await api.scene(), 7)
            self.assertEqual(api.client.reads, 3)
            api.client.reads = 0
            with self.assertRaisesRegex(BenchError, "attempt 3/3"):

                async def no_reply(service, args):
                    pass

                api.client.execute_service = no_reply
                await api.scene()

    async def test_decoder_failure_reaches_waiter_without_losing_the_recovery_channel(
        self,
    ):
        with tempfile.TemporaryDirectory(
            dir=ROOT / ".tools", prefix="scene-error-"
        ) as name:

            def sink(event):
                if "bad magic" in event.get("message", ""):
                    raise BenchError("unknown timing magic", 5)

            api = ESPHome(
                profile(name),
                sink=sink,
                client_factory=SceneClient,
                key_loader=lambda p: "unit-key-do-not-output",
            )
            await api.connect()
            self.addAsyncCleanup(api.close)
            api.emit(dict(kind="log", message="bad magic"))
            with self.assertRaisesRegex(BenchError, "unknown timing magic"):
                await api.observe(1)
            self.assertEqual(await api.scene(), 7)
