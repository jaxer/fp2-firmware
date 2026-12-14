"""Isolated transport-policy tests; no device, credential or RF verification."""

import dataclasses
import asyncio
import json
from pathlib import Path
import struct
import subprocess
import tempfile
import unittest
from unittest.mock import AsyncMock

from tests.bench.test_radar_bench import FakeAPI, FakeArtifacts, FakeProgrammer, profile
from tools.bench.profile import BenchError, FLASH_BYTES, generation_state
from tools.bench.reports import Decoder, frame_rate
from tools.bench.runner import Runner
from tools.bench.sleep_session import FrameWatch


class GateTests(unittest.TestCase):
    def test_exact_release_frame_replaces_incomplete_periodic_snapshot(self):
        import io
        from tools.bench.cli import record_event
        from tools.bench.sleep_pair import gate_summary

        decoder = Decoder("sleep")
        log = io.StringIO()

        def feed(frame, flags, parts, corrupt=False):
            data = bytearray(168)
            struct.pack_into("<I", data, 0, 20)
            struct.pack_into("<H2xf", data, 116, 30, 123.5)
            struct.pack_into(
                "<5f5H4BH",
                data,
                128,
                1,
                15,
                375,
                31,
                31,
                8,
                200,
                1,
                2,
                1,
                flags,
                3,
                0,
                1,
                8,
            )
            checksum = frame
            for value in data[:-4]:
                checksum = ((checksum ^ value) * 16777619) & 0xFFFFFFFF
            struct.pack_into("<I", data, 164, checksum ^ int(corrupt))
            for part in parts:
                payload = (
                    b"\x01\x17\x06\0\x28SGA1"
                    + struct.pack("<II", frame, part)
                    + data[28 * part : 28 * (part + 1)]
                )
                record_event(
                    log,
                    decoder,
                    dict(
                        kind="log",
                        t=frame * 0.07 + part * 0.07,
                        message=f"Radar mode targets: sequence=0 offset=0 size=45 data={payload.hex()}",
                    ),
                    0,
                )

        feed(512, 0xFF, range(6), corrupt=True)
        self.assertIsNone(decoder.sleep_gates.last)
        feed(528, 0xFF, range(3))
        feed(529, 0x8F, [0, 1, 3, 4, 5])
        self.assertIsNone(decoder.sleep_gates.last)
        feed(529, 0x8F, range(6))
        feed(544, 0x87, range(6))
        feed(560, 0x83, range(6))
        rows = [
            e["gate"]
            for e in map(json.loads, log.getvalue().splitlines())
            if e["kind"] == "sleep_gate"
        ]
        self.assertEqual(
            [r["release"] for r in rows], ["area", "tracking_timeout", "bed_exit"]
        )
        self.assertEqual(rows[0]["energy"], 123.5)
        self.assertEqual(rows[0]["below_threshold"], 31)
        self.assertEqual(rows[0]["departure_limit"], 30)
        self.assertEqual(len(bytes.fromhex(rows[0]["area_input_hex"])), 128)
        summary = gate_summary(rows, 528, 529)
        self.assertEqual([r["frame"] for r in summary["releases"]], [529])
        self.assertFalse(decoder.target_reports)
        decoder.begin_boot()
        self.assertIsNone(decoder.sleep_gates.last)


class JournalTests(unittest.TestCase):
    def test_control_evidence_decodes_without_changing_snapshot_lengths(self):
        d = Decoder("sleep")
        d.ingest(dict(kind="log", t=1, message="bench 3a=00087f12"))
        self.assertEqual(
            d.sleep_controls, dict(t=1, acks=8, mask=127, last_attribute=0x112)
        )
        d.ingest(dict(kind="log", t=2, message="bench 3a=00000000"))
        self.assertIsNone(d.sleep_controls["last_attribute"])

    def test_all_desk_writes_from_real_esp32_encoder_are_acked_for_every_sequence(self):
        import ctypes
        from tools.bench.trial_model import Trial
        from tests.support import CC, COMPONENT, FW

        Write = ctypes.CFUNCTYPE(
            None, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_size_t
        )
        State = ctypes.c_uint32 * 17
        received = []

        @Write
        def emit(_context, data, size):
            received.append(ctypes.string_at(data, size))

        with tempfile.TemporaryDirectory() as work, Trial() as esp:
            library = Path(work) / "settings.so"
            subprocess.run(
                [
                    CC,
                    "-std=c11",
                    "-shared",
                    "-fPIC",
                    "-O2",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    *FW.include_flags(),
                    "-I" + str(COMPONENT),
                    str(Path(__file__).parent / "sleep_settings.c"),
                    *(
                        str(FW[name])
                        for name in (
                            "host_link.c",
                            "mss_settings.c",
                            "radar.c",
                            "posture.c",
                            "person_detection.c",
                        )
                    ),
                    "-lm",
                    "-o",
                    str(library),
                ],
                check=True,
            )
            source = ctypes.CDLL(str(library))
            source.init.argtypes = [ctypes.c_void_p, Write]
            source.receive.argtypes = [ctypes.c_void_p, ctypes.c_size_t]
            source.snapshot.argtypes = [ctypes.POINTER(ctypes.c_uint32)]
            source.init(ctypes.create_string_buffer(3002), emit)
            for sequence in range(256):
                for attribute in (0x122, 0x143, 0x120, 0x168, 0x169, 0x170, 0x112):
                    wire = esp.desk_packet(sequence, attribute)
                    received.clear()
                    source.receive(wire, len(wire))
                    self.assertEqual(len(received), 1, (sequence, hex(attribute)))
                    self.assertTrue(
                        esp.desk_ack(received[0], attribute),
                        (sequence, hex(attribute), wire.hex()),
                    )
            state = State()
            source.snapshot(state)
            self.assertEqual(state[1], 0x42B40000)  # 90degrees, IEEE float
            self.assertEqual((state[7], state[8], state[14]), (0, 0x00C800C8, 1))

    def test_installed_esp32_trial_confirms_only_after_advancing_status_and_flash_reply(
        self,
    ):
        from tools.bench.trial_model import Trial

        with Trial(4, 2) as trial:
            for now, frames in ((1000, 3), (2000, 13), (3000, 23)):
                action, payload = trial.advance(now)
                self.assertEqual(action, trial.SEND)
                self.assertEqual(payload[6], 2 if now == 3000 else 1)
                reply = payload[:-4] + struct.pack(">I", frames)
                trial.observe(now + 10, reply)
            self.assertEqual(trial.state, trial.CONFIRMED)

    def test_recorded_silent_candidate_reaches_esp32_rollback_at_30_seconds(self):
        from tools.bench.trial_model import Trial

        # Generation4's real trial supplied no release replies at all. Normal
        # scene/transport reports cannot satisfy RadarTrial's typed exchange.
        with Trial(4, 2) as trial:
            for now in range(1000, 30000, 1000):
                self.assertEqual(trial.advance(now)[0], trial.SEND)
            self.assertNotEqual(trial.state, trial.CHECKING_ROLLBACK)
            self.assertEqual(trial.advance(30000)[0], trial.RESET)
            self.assertEqual(trial.state, trial.CHECKING_ROLLBACK)

    def test_previous_generation_or_late_reply_never_qualifies_candidate(self):
        from tools.bench.trial_model import Trial

        with Trial(4, 2) as trial:
            _, payload = trial.advance(1000)
            trial.observe(1010, payload[:11] + struct.pack(">II", 2, 100))
            trial.observe(30000, payload[:-4] + struct.pack(">I", 100))
            self.assertEqual(trial.advance(30000)[0], trial.RESET)
            self.assertEqual(trial.state, trial.CHECKING_ROLLBACK)

    def test_confirmed_generation_is_not_enough_without_exact_bank_hash(self):
        from tools.bench.artifacts import Artifacts
        from tools.release.pack_radar_release import pack_release
        from tools.release.pack_radar_image import MSS, BSS, DSS, pack_mstr, pack_rprc
        from tools.release.radar_layout import PACKAGE_OFFSETS

        package = pack_mstr(
            [
                (core, pack_rprc(address, [(address, b"unit")]))
                for core, address in ((MSS, 0x100), (BSS, 0x40000000), (DSS, 0x7E0000))
            ]
        )
        with tempfile.TemporaryDirectory() as work:
            root = Path(work)
            bundle = bytearray(b"\xff" * 0x250011)
            for offset in (PACKAGE_OFFSETS[1], *PACKAGE_OFFSETS[3:]):
                bundle[offset : offset + len(package)] = package
            bp = root / "unit.bundle"
            bp.write_bytes(bundle)
            release = pack_release(bundle, "b", 3)
            image = bytearray(b"\xff" * FLASH_BYTES)
            image[release.bank : release.bank + len(release.payload)] = release.payload
            struct.pack_into(
                "<8I", image, release.record, 1, 0xFFFFFFFE, 0, 0, 0, 0, 0, 0
            )
            path = root / "readback.bin"
            path.write_bytes(image)
            art = Artifacts(None, None)
            proof = art.verify_installed(bp, path, 3)
            self.assertTrue(proof["byte_verified"])
            self.assertEqual(proof["bank"], "b")
            with self.assertRaisesRegex(
                BenchError, "confirmed generation 3, expected 4"
            ):
                art.verify_installed(bp, path, 4)
            image[release.bank + 0xE0000 + 100] ^= 1
            path.write_bytes(image)
            with self.assertRaisesRegex(BenchError, "SHA-256 mismatch"):
                art.verify_installed(bp, path, 3)

    def test_confirmed_generation_and_torn_slots_are_distinct(self):
        image = bytearray(b"\xff" * FLASH_BYTES)
        struct.pack_into(
            "<4I", image, 0x550000, 0x52325046, 3, 3 ^ 0xFFFFFFFF, 0x52325046
        )
        struct.pack_into(
            "<8I", image, 0x540000 + 2 * 32, 0, 0xFFFFFFFF, 0, 0, 0, 0, 0, 0
        )
        image[0x540000 + 7 * 32] = 0  # Interrupted upload consumes this slot too.
        self.assertEqual(generation_state(image), dict(current=8, next=9, confirmed=3))
        self.assertEqual(
            generation_state(b"\xff" * FLASH_BYTES),
            dict(current=0, next=1, confirmed=0),
        )

    def test_missing_telemetry_does_not_prove_a_stall(self):
        watch = FrameWatch(100)
        self.assertFalse(watch.stalled())
        watch.feed("status", 101, 0)
        watch.feed("status", 130, 0)
        self.assertFalse(watch.stalled())
        watch.feed("status", 131, 0)
        self.assertTrue(watch.stalled())
        watch.feed("dss", 132, 1)
        self.assertFalse(watch.stalled())
        watch.feed("dss", 100, 0)
        self.assertFalse(watch.stalled())

    def test_recorded_fast_sleep_rate_is_accepted_over_a_minute(self):
        result = frame_rate(
            [dict(t=12 * i, frames=round(14.636 * 12 * i)) for i in range(7)],
            1000 / 70,
            0.03,
            startup=True,
        )
        self.assertGreaterEqual(result["seconds"], 60)
        self.assertTrue(result["passed"])


class SessionAPI(FakeAPI):
    def __init__(self, decoder, log):
        super().__init__(decoder)
        self.now = 100.0
        self.clock = lambda: self.now
        self.log = log
        self.fps = 14.636
        self.silent = False
        self.dead = False
        self.fail_attributes = set()
        self.missing_types = set()

    def emit(self):
        if self.silent:
            return
        frames = 0 if self.dead else round(self.fps * self.now)
        if not self.decoder.counters or self.decoder.counters[-1]["t"] < self.now:
            self.decoder.counters.append(dict(t=self.now, frames=frames))
        with self.log.open("a") as stream:
            for kind in ("sleep_observation", "sleep_path", "sleep_detail"):
                if kind in self.missing_types:
                    continue
                if kind == "sleep_detail":
                    for bank in ("cloud", "fine"):
                        stream.write(
                            json.dumps(
                                dict(
                                    kind=kind, t=self.now, detail=dict(frame_kind=bank)
                                )
                            )
                            + "\n"
                        )
                elif kind == "sleep_observation":
                    stream.write(
                        json.dumps(
                            dict(
                                kind=kind,
                                t=self.now,
                                sensor=dict(
                                    mss_acquired=1,
                                    mss_range_bin=11,
                                    mss_ever_acquired=1,
                                ),
                            )
                        )
                        + "\n"
                    )
                else:
                    stream.write(json.dumps(dict(kind=kind, t=self.now)) + "\n")

    async def observe(self, seconds, **kwargs):
        self.now += seconds
        self.emit()
        return dict(ended_at=self.now)

    async def health_window(self, generation, seconds=0):
        self.now += seconds
        self.emit()
        self.decoder.health.append(
            dict(
                t=self.now,
                command=1,
                generation=generation,
                frames=1 if self.dead else round(self.now * self.fps),
            )
        )
        return "request_radar_release_status"

    async def sleep_setting(self, attribute, **kwargs):
        self.calls.append(("setting", attribute, kwargs))
        if attribute in self.fail_attributes:
            self.now += kwargs["timeout"]
            self.emit()
            raise BenchError("timeout waiting for sleep setting acknowledgement", 4)
        return dict(attribute=attribute, status=0)

    async def sleep_desk(self, enabled=None, **kwargs):
        self.calls.append(("desk", enabled, kwargs))
        return enabled


class SessionTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.p = profile(self.root)
        self.log = self.root / "events.ndjson"
        self.log.touch()
        self.decoder = Decoder("sleep")
        self.api = SessionAPI(self.decoder, self.log)
        self.programmer = FakeProgrammer()
        self.api.programmer = self.programmer
        self.art = FakeArtifacts(self.p)
        self.messages = []
        self.r = Runner(
            self.p,
            self.api,
            self.programmer,
            self.art,
            self.messages.append,
            self.decoder,
        )

    async def run_session(self, **kwargs):
        return await self.r.sleep_session(self.root, self.log, 2, **kwargs)

    def assert_sleep_retained(self):
        self.assertEqual(self.api.current_scene, 9)
        self.assertFalse(any(c[0] == "write" for c in self.programmer.calls))
        self.assertFalse(
            any(
                c[0] == "scene" and c[1] in (3, 8)
                for c in self.api.calls
                if isinstance(c, tuple)
            )
        )

    async def test_stale_profile_generation_reset_auto_selects_one_and_updates_profile(
        self,
    ):
        self.r.profile = dataclasses.replace(
            self.p, previous_generation=13, next_generation=14
        )
        result = await self.run_session()
        self.assertEqual(result["generation"], 1)
        self.assertTrue(result["confirmed"])
        self.assertIn(("upload", 1), self.api.calls)
        stored = json.loads(self.p.path.read_text())
        self.assertEqual(
            (stored["previous_generation"], stored["next_generation"]), (1, 2)
        )
        self.assertTrue(result["frame_rate"]["passed"])
        self.assertGreaterEqual(result["frame_rate"]["seconds"], 60)
        self.assertTrue(result["gate_passed"])
        self.assert_sleep_retained()
        self.assertEqual(self.art.calls[0][0], "prepare-sleep-replay")
        self.assertTrue(result["readiness"]["passed"])
        self.assertIn(("verify-installed", 1), self.art.calls)
        await self.r.restore()
        stored = json.loads(self.p.path.read_text())
        self.assertEqual(
            (stored["previous_generation"], stored["next_generation"]), (0, 1)
        )

    async def test_readback_discards_trial_lifetime_and_scopes_iq_replay(self):
        verify = self.art.verify_installed

        def noisy_trial(*args):
            self.decoder.sleep_exhausted_frames = 93
            self.decoder.pending[0] = 42
            return verify(*args)

        self.art.verify_installed = noisy_trial
        self.art.replay_sleep = AsyncMock(return_value=dict(records=[]))
        result = await self.run_session(empty_room_check=True)
        self.assertEqual(result["requested_minutes"], 2)
        self.assertEqual(self.decoder.sleep_exhausted_frames, 0)
        self.assertFalse(self.decoder.pending)
        self.art.replay_sleep.assert_awaited_once_with(
            self.log, since=result["readiness_started"]
        )

    async def test_replay_excludes_partial_or_invalid_pre_reset_details(self):
        from tools.bench.artifacts import Artifacts

        self.log.write_text(
            json.dumps(dict(kind="sleep_detail", t=1, detail={})) + "\n"
        )
        art = Artifacts(self.p, None)
        self.assertEqual((await art.replay_sleep(self.log, since=2))["records"], [])

    async def test_empty_check_flags_tracks_without_rolling_back_or_counting_stale_vitals(
        self,
    ):
        self.decoder.vital_packets.append(
            dict(
                generation=1,
                scene=9,
                t=1,
                heart_status="reported",
                breath_status="reported",
            )
        )
        result = await self.r.sleep_session(
            self.root, self.log, 1, empty_room_check=True
        )
        self.assertTrue(
            next(call[1] for call in self.art.calls if call[0] == "build")[
                "empty_room_check"
            ]
        )
        self.assertEqual(
            result["empty_room_check"],
            dict(
                acquired_bins=[11],
                ever_tracker_target=True,
                heart_reports=0,
                breath_reports=0,
            ),
        )
        self.assertIn("empty_room", [row["phase"] for row in result["findings"]])
        self.assertTrue(result["gate_passed"])
        self.assertFalse(result["qualification_passed"])
        self.assert_sleep_retained()

    async def test_one_minute_empty_check_includes_verified_readiness_for_rate(self):
        result = await self.r.sleep_session(self.root, self.log, 1)
        self.assertTrue(result["readiness"]["passed"])
        self.assertTrue(result["gate_passed"])
        self.assertTrue(result["frame_rate"]["passed"])
        self.assertGreaterEqual(result["frame_rate"]["seconds"], 60)

    async def test_collection_control_timeouts_are_bounded_findings(self):
        collecting = False
        health = self.api.health_window
        scene = self.api.scene

        def announce(message):
            nonlocal collecting
            self.messages.append(message)
            if message.startswith("Begin "):
                collecting = True

        async def late_health(*args, **kwargs):
            if collecting:
                raise asyncio.TimeoutError
            return await health(*args, **kwargs)

        async def late_scene(*args, **kwargs):
            if collecting:
                raise asyncio.TimeoutError
            return await scene(*args, **kwargs)

        self.r.announce = announce
        self.api.health_window = late_health
        self.api.scene = late_scene
        result = await self.run_session()
        self.assertTrue(result["completed"])
        self.assertTrue(result["gate_passed"])
        self.assertEqual(result["observation_seconds"], 120)
        self.assertTrue(
            any(
                x["phase"] == "status" and "10-second" in x["message"]
                for x in result["findings"]
            )
        )
        self.assertTrue(
            any(
                x["phase"] == "verify_scene9" and "10-second" in x["message"]
                for x in result["findings"]
            )
        )
        self.assert_sleep_retained()

    async def test_collection_retries_only_the_lost_scene_readback(self):
        requests = []
        scene = self.api.scene

        async def lossy(value=None):
            if any(m.startswith("Begin ") for m in self.messages):
                requests.append(value)
                if len(requests) == 1:
                    raise asyncio.TimeoutError
                if len(requests) == 2:
                    raise BenchError("ESP32 rejected scene request", 5)
            return await scene(value)

        self.api.scene = lossy
        result = await self.run_session()
        self.assertEqual(requests, [None] * 3)
        rows = [r for r in result["controls"] if r["phase"] == "verify_scene9"]
        self.assertIn("2.5s", rows[0]["error"])
        self.assertEqual(rows[-1]["reply"], 9)
        self.assertFalse(any(f["phase"] == "verify_scene9" for f in result["findings"]))
        self.assert_sleep_retained()

    def installed_fixture(self, trigger=None):
        from unittest.mock import patch

        self.enterContext(patch("tools.bench.preflight.replay_inputs"))
        self.api.current_scene = 9

        async def read(image):
            self.programmer.calls.append(("read", str(image)))
            raw = bytearray(b"\xff" * FLASH_BYTES)
            struct.pack_into(
                "<4I", raw, 0x6A0000, 0x52325046, 20, 20 ^ 0xFFFFFFFF, 0x52325046
            )
            struct.pack_into(
                "<8I", raw, 0x540000 + 19 * 32, 1, 0xFFFFFFFE, 0, 0, 0, 0, 0, 0
            )
            Path(image).write_bytes(raw)

        self.programmer.read_releases = read
        emit = self.api.emit

        def pair():
            emit()
            if (
                self.decoder.sleep_pair
                and self.api.now - self.decoder.sleep_pair["t"] < 1
            ):
                return
            row = dict(
                frame=round(self.api.now * 14),
                t=self.api.now,
                cardiac={},
                reference={},
            )
            self.decoder.sleep_pair = row
            self.decoder.sleep_controls = dict(t=self.api.now, mask=127, acks=7)
            if trigger and self.api.now >= 110 and not trigger.exists():
                trigger.touch()
                self.triggered = self.api.now

        self.api.emit = pair

    async def test_reuse_confirmed_sleep_manual_cue_and_drain(self):
        trigger = self.root / "start"
        self.installed_fixture(trigger)
        from unittest.mock import patch

        def primary(_):
            if self.api.now - self.triggered < 165:
                raise ValueError("incomplete")
            return b"primary", dict(first_frame=1542, last_frame=3269)

        with (
            patch("tools.bench.vital_stream.QuietStream.finish", primary),
            patch(
                "tools.bench.vital_stream.TrackerStream.finish",
                return_value=(b"tracker", dict(bins=[13])),
            ),
            patch(
                "tools.bench.sleep_pair.summarize",
                side_effect=lambda *a: dict(fresh=True),
            ),
        ):
            result = await self.run_session(
                use_installed=True, seated_desk=True, pair_on_trigger=trigger
            )
        self.assertEqual(result["generation"], 20)
        self.assertEqual(result["installed_identity"]["bank"], "b")
        self.assertFalse(result["installed_identity"]["byte_verified"])
        self.assertTrue(result["gate_passed"])
        self.assertLessEqual(result["quiet_start"] - self.triggered, 0.21)
        self.assertTrue(165 <= self.api.now - result["quiet_start"] < 171)
        self.assertEqual((self.root / "tracker-iq.bin").read_bytes(), b"tracker")
        self.assertEqual(
            len([s for s in result["controls"] if s["phase"] == "arm_quiet_iq"]), 1
        )
        self.assertFalse(
            any(
                c[0] in ("build", "sleep-install-preflight", "release-bundle")
                for c in self.art.calls
            )
        )
        self.assertFalse(
            any(
                c[0] in ("upload", "trial")
                for c in self.api.calls
                if isinstance(c, tuple)
            )
        )
        self.assertEqual([x[0] for x in self.programmer.calls], ["read"])
        self.assert_sleep_retained()

    async def test_no_trigger_expires_without_cue(self):
        self.installed_fixture()
        with self.assertRaisesRegex(BenchError, "no trigger file"):
            await self.run_session(
                use_installed=True,
                seated_desk=True,
                pair_on_trigger=self.root / "start",
            )
        self.assertLess(self.api.now, 225)
        self.assertFalse(any(m.startswith("PAIRED") for m in self.messages))
        self.assert_sleep_retained()

    async def test_stale_trigger_refused_before_reset(self):
        self.log.touch()
        with self.assertRaisesRegex(BenchError, "new file"):
            await self.run_session(
                use_installed=True, seated_desk=True, pair_on_trigger=self.log
            )
        self.assertFalse(self.programmer.calls)
        self.assertFalse(self.api.calls)

    async def test_unconfirmed_install_refused(self):
        from unittest.mock import patch

        with (
            patch("tools.bench.preflight.replay_inputs"),
            self.assertRaisesRegex(BenchError, "no confirmed generation"),
        ):
            await self.run_session(use_installed=True)
        self.assertFalse(self.art.calls)

    async def test_reuse_does_not_change_wrong_scene(self):
        self.installed_fixture()
        self.api.current_scene = 3
        with self.assertRaisesRegex(BenchError, "scene 3"):
            await self.run_session(use_installed=True, seated_desk=True)
        self.assertEqual(self.api.current_scene, 3)
        self.assertFalse(self.art.calls)

    async def test_paired_session_requires_fresh_dual_reports(self):
        with self.assertRaisesRegex(BenchError, "paired DSP/MSS report"):
            await self.run_session(paired_vitals=True, seated_desk=True)
        self.assertFalse(any(m.startswith("Begin ") for m in self.messages))

    async def test_session_without_quiet_iq_support_never_cues(self):
        await self.check_paired(False)

    async def test_cardiac_pair_arms_only_on_cue_and_rejects_missing_history(self):
        await self.check_paired(True)

    async def test_new_paired_install_waits_for_checkpoint_before_ready(self):
        with self.assertRaisesRegex(BenchError, "sleep gate checkpoint"):
            await self.check_paired(True, checkpoint=False)
        self.assertFalse(any(m.startswith(("READY", "PAIRED")) for m in self.messages))

    async def check_paired(self, cardiac, checkpoint=True):
        from tools.bench.cli import record_event

        emit = self.api.emit
        frame = 0

        def pair():
            nonlocal frame
            emit()
            if self.decoder.sleep_pair and self.decoder.sleep_pair["t"] == self.api.now:
                return
            self.decoder.sleep_controls = dict(t=self.api.now, mask=127, acks=7)
            frame += 16
            if checkpoint:
                self.decoder.sleep_gates.last = dict(frame=frame, t=self.api.now)
            # Initial out-of-zone acquisition. Valid packets are distinct
            # from identical cached bytes and unstable confidence codes.
            flags = (0x8C if self.api.now >= 120 else 0x1C) | 2 | (frame // 16 % 2)
            payload = (
                bytes.fromhex("0117060028")
                + (b"SVP2" if cardiac else b"SVP1")
                + struct.pack("<IBBH", frame, flags, 15, 300)
                + bytes.fromhex("0f00005b00641c00320505020f00004600640f0064050502")
                + struct.pack("<hh", -10, 125)
            )
            with self.log.open("a") as log:
                record_event(
                    log,
                    self.decoder,
                    dict(
                        kind="log",
                        t=self.api.now,
                        message=f"Radar mode targets: sequence=0 offset=0 size=45 data={payload.hex()}",
                    ),
                    0,
                )

        observe = self.api.observe

        async def live_updates(seconds, **kwargs):
            while seconds > 1:
                await observe(1, **kwargs)
                seconds -= 1
            return await observe(seconds, **kwargs)

        self.api.emit = pair
        self.api.observe = live_updates
        if not cardiac:
            with self.assertRaisesRegex(BenchError, "lacks cardiac"):
                await self.r.sleep_session(
                    self.root, self.log, 15, paired_vitals=True, seated_desk=True
                )
            self.assertFalse(any(m.startswith("PAIRED") for m in self.messages))
            return
        result = await self.r.sleep_session(
            self.root, self.log, 15, paired_vitals=True, seated_desk=True
        )
        if cardiac:
            controls = [e for e in result["controls"] if e["phase"] == "arm_quiet_iq"]
            self.assertEqual(len(controls), 1)
            self.assertEqual(controls[0]["t"], result["quiet_start"])
            self.assertFalse(result["gate_passed"])
            self.assertTrue(any(f["phase"] == "quiet_iq" for f in result["findings"]))
        self.assertGreaterEqual(result["quiet_start"], 125)
        self.assertTrue(
            any(m.startswith("Two minutes complete") for m in self.messages)
        )
        summary = result["paired_vitals"]
        self.assertTrue(summary["fresh"])
        self.assertLess(summary["eligible_updates"], summary["updates"])
        self.assertEqual(summary["reference"]["breath"], [])
        self.assertEqual(set(summary["reference"]["heart"]), {91})
        arm = "cardiac" if cardiac else "uniform"
        self.assertLess(len(summary["reference"]["heart"]), len(summary[arm]["heart"]))
        self.assertEqual(set(summary["quiet"][arm]["breath"]), {15})
        self.assertEqual(self.decoder.sleep_pair["x_cm"], -10)
        self.decoder.begin_boot()
        self.assertIsNone(self.decoder.sleep_pair_since)

    async def test_explicit_mismatch_names_actual_current_and_never_uploads(self):
        with self.assertRaisesRegex(
            BenchError, r"generation 14 not equal to current\+1 \(0\+1=1\)"
        ):
            await self.run_session(generation=14)
        self.assertFalse(
            any(c[0] == "upload" for c in self.api.calls if isinstance(c, tuple))
        )
        self.assertEqual([x[0] for x in self.programmer.calls], ["read"])

    async def test_ack_timeout_cannot_extend_readiness_past_sixty_seconds(self):
        self.api.fail_attributes = {0x143}
        result = await self.run_session(seated_desk=True)
        failed = [
            c
            for c in self.api.calls
            if isinstance(c, tuple) and c[:2] == ("setting", 0x143)
        ]
        self.assertEqual(len(failed), 3)
        self.assertTrue(all(c[2]["timeout"] <= 1.25 for c in failed))
        saved = json.loads((self.root / "sleep-session.json").read_text())
        self.assertEqual(len(saved["settings"][2]["attempts"]), 3)
        self.assertTrue(result["readiness"]["passed"])
        self.assertTrue(result["collection_started"])
        self.assertEqual(saved["settings"][2]["status"], "unacknowledged")
        self.assertEqual(len(saved["settings"]), 8)
        self.assert_sleep_retained()

    async def test_all_missing_acks_share_budget_and_cannot_starve_later_settings(self):
        self.api.fail_attributes = {0x122, 0x143, 0x120, 0x168, 0x169, 0x170, 0x112}
        result = await self.run_session(seated_desk=True)
        self.assertTrue(result["readiness"]["passed"])
        self.assertLess(result["readiness"]["seconds"], 48)
        self.assertEqual(len(result["settings"]), 8)
        self.assertTrue(
            all(x["status"] == "unacknowledged" for x in result["settings"][1:])
        )
        self.assertEqual(
            {
                x[1]
                for x in self.api.calls
                if isinstance(x, tuple) and x[0] == "setting"
            },
            self.api.fail_attributes,
        )
        self.assert_sleep_retained()

    async def test_lost_first_angle_ack_is_retried_without_blocking_remaining_writes(
        self,
    ):
        original = self.api.sleep_setting
        attempts = 0

        async def lossy(attribute, **kwargs):
            nonlocal attempts
            if attribute == 0x120:
                attempts += 1
                if attempts == 1:
                    self.api.now += kwargs["timeout"]
                    raise BenchError(
                        "timeout waiting for sleep setting acknowledgement", 4
                    )
            return await original(attribute, **kwargs)

        self.api.sleep_setting = lossy
        result = await self.run_session(seated_desk=True)
        self.assertEqual(attempts, 2)
        self.assertEqual(len(result["settings"]), 8)
        self.assertTrue(all(x["status"] == "acknowledged" for x in result["settings"]))
        self.assertTrue(result["readiness"]["passed"])
        self.assert_sleep_retained()

    async def test_rate_outside_tolerance_is_a_finding_without_rollback(self):
        self.api.fps = 5
        result = await self.run_session()
        self.assertFalse(result["frame_rate"]["passed"])
        self.assertTrue(any(f["phase"] == "rate" for f in result["findings"]))
        self.assertTrue(result["completed"])
        self.assert_sleep_retained()

    async def test_timing_fault_margin_and_cap_failures_never_change_scene(self):
        from tests.bench.test_bench_modes import snapshot

        emit = self.api.emit

        def expensive_frame():
            emit()
            snapshot(
                self.decoder,
                "sleep",
                round(self.api.now * 10),
                total=39000000,
                longest=39000000,
                overruns=1,
                budget_exhausted=1,
                fault=1,
            )

        self.api.emit = expensive_frame
        result = await self.run_session()
        self.assertFalse(result["timing"]["budget_passed"])
        self.assertFalse(result["timing"]["caps_passed"])
        self.assertFalse(result["timing"]["margin_passed"])
        self.assertTrue(result["timing"]["faults"])
        self.assertTrue(result["completed"])
        self.assert_sleep_retained()

    async def test_thirty_seconds_of_observed_stall_can_restore(self):
        def announce(message):
            self.messages.append(message)
            if message.startswith("Begin "):
                self.api.dead = True

        self.r.announce = announce
        result = await self.run_session()
        self.assertFalse(result["completed"])
        self.assertTrue(result["restored_known_good"])
        self.assertEqual(result["restore_reason"], "nonadvancing_counter_30s")
        self.assertEqual(
            [c[0] for c in self.programmer.calls], ["read", "read", "write"]
        )

    async def test_missing_telemetry_and_replay_failure_never_restore(self):
        self.api.silent = True
        self.art.replay_sleep = AsyncMock(side_effect=ValueError("no slices"))
        with self.assertRaisesRegex(BenchError, "60-second deadline"):
            await self.run_session()
        self.art.replay_sleep.assert_not_awaited()
        self.assert_sleep_retained()

    async def test_healthy_prefix_then_blackout_fails_collection_but_retains_sleep(
        self,
    ):
        emit = self.api.emit

        def prefix():
            if self.api.now <= 110:
                emit()

        self.api.emit = prefix
        result = await self.run_session()
        self.assertTrue(result["completed"])
        self.assertFalse(result["gate_passed"])
        self.assertGreater(result["observations"]["sleep_observation"], 0)
        self.assertFalse(result["telemetry"]["sleep_observation"]["fresh"])
        self.assert_sleep_retained()

    async def test_loader_failure_restores_the_known_good_image_once(self):
        self.api.upload_errors = [BenchError("loader rejected")] * self.p.retries
        with self.assertRaisesRegex(BenchError, "retry limit"):
            await self.run_session()
        self.assertEqual([c[0] for c in self.programmer.calls].count("write"), 1)

    async def test_recorded_rollback_aborts_before_scene_settings_or_collection(self):
        self.api.trial = AsyncMock(
            side_effect=BenchError("Previous radar release is processing frames", 5)
        )
        with self.assertRaisesRegex(BenchError, "installation aborted"):
            await self.run_session(seated_desk=True)
        self.assertFalse(
            any(
                isinstance(c, tuple)
                and c[0] in ("desk", "setting", "observe", "health-window")
                for c in self.api.calls
            )
        )
        self.assertEqual([c[0] for c in self.programmer.calls], ["read"])
        self.assertFalse(
            any(isinstance(c, tuple) and c == ("scene", 9) for c in self.api.calls)
        )
        self.assertEqual(
            json.loads((self.root / "sleep-session.json").read_text())["phase"],
            "installation_failed",
        )

    async def missing_type_aborts(self, kind):
        self.api.missing_types = {kind}
        with self.assertRaisesRegex(BenchError, "60-second deadline.*" + kind):
            await self.run_session()
        saved = json.loads((self.root / "sleep-session.json").read_text())["result"]
        self.assertFalse(saved["collection_started"])
        self.assertLessEqual(saved["readiness"]["seconds"], 60)
        self.art.replay_sleep = AsyncMock()
        self.assert_sleep_retained()

    async def test_missing_path_aborts_before_collection(self):
        await self.missing_type_aborts("sleep_path")

    async def test_missing_iq_aborts_before_collection(self):
        await self.missing_type_aborts("sleep_detail")

    async def test_missing_observation_aborts_before_collection(self):
        await self.missing_type_aborts("sleep_observation")

    async def test_readback_hash_mismatch_never_reaches_settings_or_collection(self):
        from unittest.mock import Mock

        self.art.verify_installed = Mock(
            side_effect=BenchError("installed release-bank SHA-256 mismatch", 5)
        )
        with self.assertRaisesRegex(BenchError, "SHA-256 mismatch"):
            await self.run_session(seated_desk=True)
        self.assertFalse(
            any(
                isinstance(c, tuple)
                and c[0] in ("desk", "setting", "observe", "health-window")
                for c in self.api.calls
            )
        )

    async def test_different_running_generation_aborts_immediately(self):
        self.api.health_window = AsyncMock(
            side_effect=BenchError("running generation2 differs from requested3", 5)
        )
        with self.assertRaisesRegex(BenchError, "running generation2"):
            await self.run_session()
        self.assertEqual(self.api.now, 100)
        self.assertFalse(
            any(isinstance(c, tuple) and c == ("scene", 9) for c in self.api.calls)
        )

    async def test_post_hash_reboot_frames_zero_are_polled_until_progress(self):
        original = self.api.health_window
        startup = [0, 0, 3, 13]

        async def health(*args, **kwargs):
            result = await original(*args, **kwargs)
            if startup:
                self.decoder.health[-1]["frames"] = startup.pop(0)
            return result

        self.api.health_window = health
        result = await self.run_session()
        self.assertEqual(startup, [])
        self.assertTrue(result["readiness"]["passed"])
        self.assertGreaterEqual(result["readiness"]["seconds"], 1.0)

    async def test_wrong_scene_readback_aborts_before_collection(self):
        self.api.scene = AsyncMock(return_value=3)
        with self.assertRaisesRegex(BenchError, "scene 3, expected9"):
            await self.run_session()
        self.assertFalse(
            json.loads((self.root / "sleep-session.json").read_text())["result"][
                "collection_started"
            ]
        )

    async def test_unsafe_mmio_is_rejected_before_ti_build_or_device_access(self):
        self.art.sleep_sources_preflight = AsyncMock(
            side_effect=BenchError("reserved TPCC read0x50010184", 2)
        )
        self.art.build = AsyncMock()
        with self.assertRaisesRegex(BenchError, "reserved TPCC"):
            await self.run_session()
        self.art.build.assert_not_awaited()
        self.assertEqual(self.api.calls, [])
        self.assertEqual(self.programmer.calls, [])

    async def test_readiness_does_not_count_stale_records(self):
        self.api.silent = True
        self.log.write_text(
            "\n".join(
                json.dumps(dict(t=99, kind=k))
                for k in ("sleep_path", "sleep_detail", "sleep_observation")
            )
            + "\n"
        )
        with self.assertRaisesRegex(
            BenchError, "60-second deadline.*sleep_observation"
        ):
            await self.run_session()
