"""Sleep collection policy: findings never roll back a working application."""

import asyncio
import os
import time
from pathlib import Path
from .profile import BenchError, write_json
from .reports import ATTRIBUTES, EXPECTED_FPS, frame_rate, timing_report


DESK_SETTINGS = (
    "INSTALLATION_ORIENTATION",
    "SENSOR_ORIENTATION",
    "INSTALLATION_ANGLE",
    "SLEEP_ZONE_MOUNT",
    "SLEEP_ZONE_SIZE",
    "ROOM_PLACEMENT",
    "TARGETS_ENABLED",
)


async def control(api, result, phase, issue, *, timeout, attempts=1):
    """Retry only idempotent commands. Bound dispatch and reply together."""
    for attempt in range(1, attempts + 1):
        row = dict(phase=phase, attempt=attempt, t=api.clock())
        result.setdefault("controls", []).append(row)
        try:
            response = await asyncio.wait_for(issue(), timeout)
            row["status"] = "acknowledged"
            if isinstance(response, (bool, int, str)):
                row["reply"] = response
            return response
        except (asyncio.TimeoutError, BenchError) as error:
            if isinstance(error, asyncio.TimeoutError):
                error = BenchError(f"no reply within {timeout:g}s", 4)
            row["error"] = str(error)
            busy = str(error) in (
                "ESP32 rejected scene request",
                "ESP32 rejected desk override",
                "ESP32 rejected sleep setting",
            )
            if attempt == attempts or (error.code != 4 and not busy):
                raise BenchError(
                    f"{phase} attempt {attempt}/{attempts}: {error}", error.code
                ) from None
        finally:
            row["seconds"] = api.clock() - row["t"]
        await api.observe(0.5)


class FrameWatch:
    """Require observed counters covering 30 seconds, not merely missing logs."""

    def __init__(self, started):
        self.started = started
        self.sources = {}
        self.progress = started
        self.latest = started

    def feed(self, name, stamp, value):
        if stamp < self.started:
            return
        before = self.sources.get(name)
        if before and stamp <= before[0]:
            return
        if before is None or value != before[1]:
            self.progress = max(self.progress, stamp)
        self.sources[name] = (stamp, value)
        self.latest = max(self.latest, stamp)

    def scan(self, decoder, generation):
        for sample in decoder.counters:
            self.feed("mss", sample["t"], sample["frames"])
        for sample in decoder.health:
            if sample["generation"] == generation:
                self.feed("status", sample["t"], sample["frames"])
        for sample in decoder.samples:
            if sample.get("application") == "sleep":
                self.feed("dss", sample["t"], sample["frame"])

    def stalled(self):
        return bool(self.sources) and self.latest - self.progress >= 30


class SleepSession:
    def __init__(self, runner, directory, log):
        self.r = runner
        self.directory = Path(directory)
        self.log = Path(log)
        self.clock = getattr(runner.api, "clock", time.monotonic)
        self.findings = []
        self.settings = []
        self.watch = None
        self.result = {}
        self.precondition_phase = "not_started"
        self.readiness_deadline = None
        self.settings_deadline = None
        self.settings_remaining = 0

    def finding(self, phase, error, **extra):
        self.findings.append(dict(phase=phase, message=str(error), **extra))
        self.r.announce(
            "Sleep session finding (" + phase + "): " + str(error) + "; retain sleep."
        )
        self.save(phase)

    def save(self, phase):
        write_json(
            self.directory / "sleep-session.json",
            dict(
                phase=phase,
                findings=self.findings,
                settings=self.settings,
                result=self.result,
            ),
        )

    async def check_progress(self):
        self.watch.scan(self.r.decoder, self.result["generation"])
        if not self.watch.stalled():
            return True
        self.finding(
            "stalled",
            "observed frame counters did not advance for at least 30 seconds",
            counters=self.watch.sources,
            seconds=self.watch.latest - self.watch.progress,
        )
        if self.result.get("use_installed"):
            self.result["collection_failed"] = True
            return False
        self.save("before_dead_counter_restore")
        await self.r.restore()
        self.result.update(
            application_retained=False,
            restored_known_good=True,
            restore_reason="nonadvancing_counter_30s",
        )
        return False

    async def setting(self, name, operation):
        entry = dict(name=name, attempts=[])
        self.settings.append(entry)
        budget = 4.0
        if self.settings_deadline is not None:
            budget = min(
                budget,
                max(0, self.settings_deadline - self.clock())
                / max(1, self.settings_remaining),
            )
            self.settings_remaining = max(0, self.settings_remaining - 1)
        write_deadline = self.clock() + budget
        for attempt in range(1, 4):
            started = self.clock()
            self.save("setting_" + name)
            remaining = min(1.25, max(0, write_deadline - started) / (4 - attempt))
            if remaining <= 0:
                break
            try:
                reply = await asyncio.wait_for(operation(remaining), remaining)
                entry["attempts"].append(
                    dict(
                        attempt=attempt,
                        status="acknowledged",
                        seconds=self.clock() - started,
                        reply=reply,
                    )
                )
                entry["status"] = "acknowledged"
                self.save("setting_" + name)
                self.r.announce(
                    f"{name} ACK in {self.clock() - started:.3f}s (attempt {attempt}/3)."
                )
                return await self.check_progress()
            except (BenchError, asyncio.TimeoutError) as error:
                if isinstance(error, asyncio.TimeoutError):
                    error = BenchError(
                        "setting action/ACK exceeded its shared budget", 4
                    )
                entry["attempts"].append(
                    dict(
                        attempt=attempt,
                        status="finding",
                        seconds=self.clock() - started,
                        error=str(error),
                    )
                )
                self.finding("setting_" + name, error, attempt=attempt)
                if not await self.check_progress():
                    return False
                if attempt < 3:
                    try:
                        await asyncio.wait_for(
                            self.r.api.observe(0.1, reconnect=True), 0.25
                        )
                    except BenchError as observed:
                        self.finding("setting_retry_observation", observed)
                    except asyncio.TimeoutError:
                        pass
        entry["status"] = "unacknowledged"
        if not entry["attempts"]:
            self.finding(
                "setting_" + name,
                "shared settings budget exhausted; value not acknowledged",
            )
        self.save("setting_" + name)
        return True

    async def verify_scene(self):
        # The profile's single reply timeout can exceed the entire 10 s
        # verification window. Reserve room for three independent GETs.
        scene = await control(
            self.r.api,
            self.result,
            "verify_scene9",
            self.r.api.scene,
            timeout=2.5,
            attempts=3,
        )
        if scene != 9:
            raise BenchError(f"sleep readback returned scene {scene}, expected 9", 5)
        self.result["scene"] = scene

    def telemetry_since(self, started):
        import json

        records = {
            name: [] for name in ("sleep_observation", "sleep_path", "sleep_detail")
        }
        with self.log.open() as stream:
            for line in stream:
                event = json.loads(line)
                kind = event.get("kind")
                if kind in records and event.get("t", -1) >= started:
                    records[kind].append(event)
        return records

    async def preconditions(self, seated_desk):
        """One 60-second deadline after confirmation; no old-image collection.

        Readback holds RESET because the programmer cannot safely read a live
        NOR. A confirmed release survives this reboot. Only after comparing the
        full bank do we trust fresh STATUS/scene/diagnostic replies from it.
        """
        deadline = self.startup + 60
        self.readiness_deadline = deadline

        async def bounded(phase, operation):
            self.precondition_phase = phase
            self.save("precondition_" + phase)
            remaining = deadline - self.clock()
            if remaining <= 0:
                if hasattr(operation, "close"):
                    operation.close()
                raise BenchError(
                    "sleep readiness 60-second deadline expired at " + phase, 5
                )
            try:
                result = await asyncio.wait_for(operation, remaining)
                if self.clock() > deadline:
                    raise asyncio.TimeoutError
                return result
            except asyncio.TimeoutError:
                raise BenchError(
                    "sleep readiness 60-second deadline expired at " + phase, 5
                ) from None

        reuse = self.result.get("use_installed")
        if reuse:
            await bounded("connect", self.r.api.connect())
            self.r.api.require(
                "request_radar_scene",
                "hold_radar_reset",
                "reset_radar",
                "request_radar_release_status",
            )
            if seated_desk:
                self.r.api.require("configure_sleep_desk", "request_sleep_setting")
        state = await bounded(
            "bundle_readback",
            self.r.read_generation(self.directory, releases_only=True),
        )
        if reuse:
            # One immutable recording per boot. This read also resets the recorder.
            import hashlib
            from tools.release.pack_radar_release import BANKS, BANK_SIZE, JOURNAL

            generation = state["confirmed"]
            if generation <= 0:
                raise BenchError(
                    "no confirmed generation in the journal, refusing installed collection",
                    5,
                )
            raw = Path(state["readback"]).read_bytes()
            bank = ("a", "b")[raw[JOURNAL + 32 * (generation - 1)]]
            start = BANKS[bank]
            identity = dict(
                generation=generation,
                bank=bank,
                readback=state["readback"],
                byte_verified=False,
                bank_sha256=hashlib.sha256(raw[start : start + BANK_SIZE]).hexdigest(),
            )
            self.result.update(generation=generation, confirmed=True)
        else:
            identity = self.r.artifacts.verify_installed(
                self.result["bundle_path"], state["readback"], self.result["generation"]
            )
        self.result["installed_identity"] = identity
        started = self.clock()
        self.result["readiness_started"] = started
        # Qualify the verified boot only. Both the previous release and the
        # trial can have emitted complete snapshots before readback reset.
        self.r.decoder.begin_boot()
        # A confirmed-bank read requires a reboot. Frames0 is a valid startup
        # reply, not evidence that the freshly rebooted application is dead.
        # Require two advancing samples inside the remaining overall deadline.
        while True:
            try:
                await bounded(
                    "running_generation",
                    self.r.api.health_window(self.result["generation"], seconds=0),
                )
            except BenchError as error:
                if (
                    error.code != 4
                    and "ESP32 rejected the read-only post-confirmation status request"
                    not in str(error)
                ):
                    raise
                self.result.setdefault("readiness_status_errors", []).append(str(error))
            health = [
                x
                for x in self.r.decoder.health
                if x["t"] >= started and x["command"] == 1
            ]
            if any(x["generation"] != self.result["generation"] for x in health):
                raise BenchError(
                    "sleep readiness: running generation differs from uploaded generation",
                    5,
                )
            if len(health) >= 2 and health[-1]["frames"] > health[0]["frames"]:
                break
            await bounded(
                "startup frames not advancing", self.r.api.observe(0.5, reconnect=True)
            )
        self.result["running_generation"] = health[-1]["generation"]

        # Query first. Rewriting an already-selected9 adds flash/restart work.
        async def query_scene():
            last = None
            for attempt in range(3):
                try:
                    return await asyncio.wait_for(self.r.api.scene(), 5)
                except asyncio.TimeoutError:
                    last = "scene readback exceeded5seconds"
                except BenchError as error:
                    if error.code != 4 and str(error) != "ESP32 rejected scene request":
                        raise
                    last = str(error)
                if attempt < 2:
                    await self.r.api.observe(1, reconnect=True)
            raise BenchError(
                "sleep readiness scene readback failed after3bounded attempts: "
                + str(last),
                5,
            )

        scene = await bounded("scene9", query_scene())
        if scene != 9 and not reuse:
            scene = await bounded("select_scene9", self.r.api.scene(9))
        if scene != 9:
            raise BenchError(f"sleep readiness: scene {scene}, expected9", 5)
        self.result["scene"] = 9
        if reuse and self.paired_vitals:
            while not self.r.decoder.sleep_pair:
                await bounded(
                    "installed paired telemetry",
                    self.r.api.observe(0.5, reconnect=True),
                )
            if "cardiac" not in self.r.decoder.sleep_pair:
                raise BenchError("installed release lacks paired cardiac telemetry", 5)
        if seated_desk:
            # Share24seconds across all eight operations; preserve at least
            # 12seconds of the original60-second bound for telemetry checks.
            self.settings_deadline = min(self.clock() + 24, deadline - 12)
            self.settings_remaining = 8
            alive = await bounded(
                "RAM_ORIENTATION",
                self.setting(
                    "RAM_ORIENTATION",
                    lambda timeout: self.r.api.sleep_desk(True, timeout=timeout),
                ),
            )
            for name in DESK_SETTINGS:
                if not alive:
                    raise BenchError(
                        "sleep readiness: observed frame counter stalled", 5
                    )
                alive = await bounded(
                    name,
                    self.setting(
                        name,
                        lambda timeout, name=name: self.r.api.sleep_setting(
                            ATTRIBUTES["FP2_ATTR_" + name], timeout=timeout
                        ),
                    ),
                )
            scene = await bounded("scene9_after_settings", query_scene())
            if scene != 9:
                raise BenchError(
                    f"sleep readiness: settings left scene {scene}, expected9", 5
                )
        while True:
            rows = self.telemetry_since(started)
            missing = [name for name, events in rows.items() if not events]
            kinds = {
                event.get("detail", {}).get("frame_kind")
                for event in rows["sleep_detail"]
            }
            missing.extend(
                "sleep_detail/" + kind
                for kind in ("cloud", "fine")
                if kind not in kinds
            )
            if self.paired_vitals:
                pair = self.r.decoder.sleep_pair
                if not pair or pair["t"] < started:
                    missing.append("paired DSP/MSS report")
                elif "cardiac" not in pair:
                    raise BenchError(
                        "paired release lacks cardiac estimates and quiet history support",
                        5,
                    )
                checkpoint = self.r.decoder.sleep_gates.last
                if not reuse and (not checkpoint or checkpoint["t"] < started):
                    missing.append("sleep gate checkpoint")
                controls = self.r.decoder.sleep_controls
                if controls.get("mask") != 0x7F or controls.get("t", -1) < started:
                    missing.append("full seated preset ACK mask")
            if not missing:
                break
            self.result["readiness_missing"] = missing
            await bounded(
                "telemetry: " + ", ".join(missing),
                self.r.api.observe(
                    min(2, max(0.001, deadline - self.clock())), reconnect=True
                ),
            )
        if getattr(self, "trigger", None) and os.path.lexists(self.trigger):
            raise BenchError("trigger appeared before READY, use a fresh path", 5)
        self.result["readiness"] = dict(
            passed=True,
            seconds=self.clock() - self.startup,
            records={kind: len(events) for kind, events in rows.items()},
            generation=health[-1]["generation"],
            scene=9,
        )
        self.result["readiness_missing"] = []
        self.readiness_deadline = None
        self.result.update(installed_verified=True, verified_application="sleep")
        proof = (
            "confirmed journal, bank hash recorded"
            if reuse
            else "confirmed bank bytes/hash match"
        )
        self.r.announce(
            "READY: "
            + proof
            + "; running generation="
            + str(health[-1]["generation"])
            + "; scene9; fresh observation, path and complete IQ. Timed collection starts now."
        )
        self.save("ready")

    async def run(
        self,
        minutes,
        *,
        seated_desk=False,
        generation=None,
        empty_room_check=False,
        vital_history=False,
        paired_vitals=False,
        use_installed=False,
        pair_on_trigger=None,
    ):
        if pair_on_trigger is not None:
            pair_on_trigger = Path(pair_on_trigger)
            if (
                not seated_desk
                or os.path.lexists(pair_on_trigger)
                or not pair_on_trigger.parent.is_dir()
            ):
                raise BenchError(
                    "pair trigger requires seated desk and a new file in an existing directory",
                    2,
                )
            paired_vitals = True
        self.trigger = pair_on_trigger
        self.paired_vitals = paired_vitals
        if not 1 <= minutes <= 10080:
            raise BenchError("sleep-session minutes must be 1..10080", 2)
        # Native replay and the normal build/fit preflights finish before API,
        # reset, generation readback or programmer access.
        if use_installed:
            if generation is not None or vital_history or empty_room_check:
                raise BenchError("incompatible installed session options", 2)
            self.result = dict(
                use_installed=True, confirmed=False, reuse_started=self.clock()
            )
            from .preflight import replay_inputs

            replay_inputs()
        else:
            await self.r.artifacts.prepare_sleep_replay(self.directory / "replay")
        try:
            if not use_installed:
                self.result = await self.r.release(
                    self.directory,
                    generation,
                    app="sleep",
                    timing=True,
                    diagnostic_session=True,
                    empty_room_check=empty_room_check,
                    **({"vital_history": True} if vital_history else {}),
                    **({"paired_vitals": True} if paired_vitals else {}),
                )
        except BenchError as error:
            self.result = dict(
                confirmed=False,
                collection_started=False,
                error=str(error),
                installation=getattr(error, "details", None),
            )
            self.save("installation_failed")
            if getattr(error, "loader_failure", False):
                await self.r.restore()
            raise
        self.startup = self.result["reuse_started" if use_installed else "confirmed_at"]
        self.findings.extend(self.result.pop("findings", []))
        self.result.update(
            application_retained=True,
            installed_verified=False,
            verified_application=None,
            collection_started=False,
            log=str(self.log),
            requested_minutes=minutes,
        )
        self.watch = FrameWatch(self.clock())
        try:
            await self.preconditions(seated_desk)
        except BenchError as error:
            self.result.update(
                collection_started=False,
                readiness=dict(
                    passed=False,
                    phase=self.precondition_phase,
                    reason=str(error),
                    seconds=self.clock() - self.startup,
                ),
            )
            self.save("readiness_failed")
            error.details = self.result
            raise
        alive = True
        started = self.clock()
        deadline = started + minutes * 60
        last_status = started - 10
        last_scene = started
        self.result["collection_started"] = True
        if pair_on_trigger:
            self.result["pair_trigger"] = str(pair_on_trigger)
            self.r.announce(
                f"Waiting up to {minutes:g} minutes. Create {pair_on_trigger} when seated."
            )
        else:
            self.r.announce(
                f"Begin {minutes:g}-minute sleep collection now; retain scene9 on soft findings. Log: {self.log}"
            )
        if paired_vitals:
            self.r.announce(
                "Work normally at 1–1.5 m. Wait for the PAIRED cue before pausing typing."
            )
            cue = None
            resumed = False
        self.save("observing")
        while alive and self.clock() < deadline:
            remaining = deadline - self.clock()
            waiting = pair_on_trigger is not None and cue is None
            try:
                await asyncio.wait_for(
                    self.r.api.observe(
                        min(0.2 if waiting else 5, remaining), reconnect=True
                    ),
                    min(20, remaining + 1),
                )
            except (BenchError, asyncio.TimeoutError) as error:
                self.finding("observation", str(error) or "observation timeout")
                # Callbacks already persisted the raw events; a full control
                # queue must not turn a collection finding into a reset loop.
                if getattr(self.r.api, "overflow", False):
                    self.r.api.overflow = False
                    self.r.api.drain()
                await asyncio.sleep(min(1, max(0, deadline - self.clock())))
            if not await self.check_progress():
                alive = False
                break
            if paired_vitals and not resumed:
                since = self.r.decoder.sleep_pair_since
                now = self.clock()
                pair = self.r.decoder.sleep_pair
                if waiting and not pair_on_trigger.is_file():
                    continue
                if waiting and (not pair or now - pair["t"] >= 3):
                    raise BenchError(
                        "trigger received but paired telemetry is stale", 5
                    )
                if waiting or (
                    cue is None
                    and deadline - now >= 120
                    and since is not None
                    and now - pair["t"] < 3
                    and now - since >= 5
                ):
                    self.result["last_frame_before_cue"] = pair["frame"]
                    # Reassert the first, already applied desk setting. Only
                    # a complete preset arms this idempotent timing hook.
                    if not waiting and deadline - now < 600:
                        self.finding(
                            "quiet_iq",
                            "insufficient time to record and transmit two minutes",
                        )
                        resumed = True
                        continue
                    try:
                        await control(
                            self.r.api,
                            self.result,
                            "arm_quiet_iq",
                            lambda: self.r.api.sleep_setting(
                                ATTRIBUTES["FP2_ATTR_INSTALLATION_ORIENTATION"],
                                timeout=1.5,
                            ),
                            timeout=2,
                            attempts=3,
                        )
                    except BenchError as error:
                        self.finding("quiet_iq", error)
                        if waiting:
                            raise
                        resumed = True
                        continue
                    cue = self.clock()
                    if waiting:
                        deadline = cue + 600
                        last_status = last_scene = cue
                    self.result["quiet_start"] = cue
                    self.r.announce(
                        "PAIRED — sit back naturally and pause typing for two minutes now. No fixed pose."
                    )
                if cue is not None and now - cue >= 120:
                    self.r.announce("Two minutes complete. Resume normal work.")
                    resumed = True
            if pair_on_trigger and cue is not None and self.clock() - cue >= 150:
                # The existing firmware sends the frozen capture only after
                # all 1728 rows are recorded. Stop on verified completeness, not time.
                try:
                    primary, _ = self.r.decoder.quiet_stream.finish()
                    self.r.decoder.tracker_stream.finish(primary)
                except ValueError:
                    pass
                else:
                    break
            if self.clock() - last_status >= 10 and deadline - self.clock() >= 10:
                last_status = self.clock()
                try:
                    await asyncio.wait_for(
                        self.r.api.health_window(self.result["generation"], seconds=0),
                        10,
                    )
                except asyncio.TimeoutError:
                    self.finding(
                        "status", "STATUS poll exceeded its10-second collection budget"
                    )
                except BenchError as error:
                    if "running generation" in str(error):
                        self.result.update(
                            collection_failed=True, installed_verified=False
                        )
                        self.save("running_generation_changed")
                        error.details = self.result
                        raise
                    self.finding("status", error)
                if not await self.check_progress():
                    alive = False
                    break
            if self.clock() - last_scene >= 60 and deadline - self.clock() > 10:
                try:
                    await asyncio.wait_for(self.verify_scene(), 10)
                except (BenchError, asyncio.TimeoutError) as error:
                    self.finding(
                        "verify_scene9",
                        f"scene unverified within 10-second collection budget ({error})",
                    )
                last_scene = self.clock()
            self.save("observing")
        if pair_on_trigger and cue is None and alive:
            self.save("trigger_timeout")
            raise BenchError(
                f"no trigger file within {minutes:g} minutes, capture not armed", 5
            )
        self.result.update(
            completed=alive,
            observation_seconds=self.clock() - started,
            settings=self.settings,
            control_evidence=dict(self.r.decoder.sleep_controls),
        )
        if self.r.decoder.sleep_controls:
            self.r.announce(
                "MSS control evidence: accepted preset mask="
                + hex(self.r.decoder.sleep_controls["mask"])
                + " (all seven=0x7f), ACK count="
                + str(self.r.decoder.sleep_controls["acks"])
                + "."
            )
        # Include the verified post-reboot readiness prefix. A nominal minute
        # otherwise contains <60seconds between its first/last periodic samples
        # and produces a false short-window finding in --empty-room-check.
        rate_started = self.result["readiness_started"]
        samples = [x for x in self.r.decoder.counters if x["t"] >= rate_started]
        if len(samples) < 2:
            samples = [
                x
                for x in self.r.decoder.health
                if x["t"] >= rate_started
                and x["generation"] == self.result["generation"]
                and x["command"] == 1
            ]
        if samples:
            samples = [x for x in samples if x["t"] >= samples[-1]["t"] - 120]
        try:
            rate = frame_rate(samples, EXPECTED_FPS["sleep"], 0.03, startup=True)
            rate["scope"] = "verified_post_reboot_including_readiness"
            rate["passed"] = rate["passed"] and rate["seconds"] >= 60
            self.result["frame_rate"] = rate
            if not rate["passed"]:
                self.finding(
                    "rate", "60-second/3% rate qualification failed", rate=rate
                )
        except BenchError as error:
            self.finding("rate", error)
        try:
            report = timing_report(self.r.decoder, app="sleep")
            self.result["timing"] = dict(
                longest=report["lifetime"],
                budget_passed=report["budget_passed"],
                caps_passed=report["caps_passed"],
                margin_passed=report["margin_passed"],
                faults=report["faults"],
            )
            for key in ("budget_passed", "caps_passed", "margin_passed"):
                if not report[key]:
                    reason = key + "=false"
                    if key == "caps_passed":
                        reason += f"; truncated frames={report['lifetime'].get('exhausted_frames')}, deadline overruns={report['lifetime'].get('deadline_overruns')}"
                    self.finding("timing", reason)
            if report["faults"]:
                self.finding("timing", "fault words reported", faults=report["faults"])
        except BenchError as error:
            self.finding("timing", error)
        try:
            if use_installed:
                await self.r.artifacts.prepare_sleep_replay(self.directory / "replay")
            self.result["replay"] = await self.r.artifacts.replay_sleep(
                self.log, since=rate_started
            )
            errors = [
                row
                for row in self.result["replay"]["records"]
                if "error" in row or row.get("replay_passed") is False
            ]
            if errors:
                self.finding(
                    "replay",
                    f"{len(errors)} recorded slices have invalid or mismatching spectra; see replay fields",
                )
        except (ValueError, OSError) as error:
            self.finding("replay", error)
            self.result["replay"] = dict(records=[], error=str(error))
        import json

        # Settings/trial traffic cannot stand in for the requested observation
        # window. Missing fresh telemetry fails collection without rolling back.
        ended = started + self.result["observation_seconds"]
        limits = {"sleep_observation": 30, "sleep_path": 90, "sleep_detail": 240}
        times = {kind: [] for kind in limits}
        pairs = []
        gates = []
        acquired_bins = set()
        ever_tracker_target = False
        telemetry_start = self.result["readiness_started"]
        with self.log.open() as stream:
            for line in stream:
                event = json.loads(line)
                kind = event.get("kind")
                stamp = event.get("t", -1)
                if (
                    paired_vitals
                    and kind == "sleep_pair"
                    and telemetry_start <= stamp <= ended
                ):
                    pairs.append(event["pair"])
                if (
                    paired_vitals
                    and kind == "sleep_gate"
                    and telemetry_start <= stamp <= ended
                ):
                    gates.append(event["gate"])
                if kind in times and telemetry_start <= stamp <= ended:
                    times[kind].append(stamp)
                if (
                    empty_room_check
                    and kind == "sleep_observation"
                    and telemetry_start <= stamp <= ended
                ):
                    sensor = event["sensor"]
                    ever_tracker_target |= bool(sensor.get("mss_ever_acquired"))
                    if sensor.get("mss_acquired"):
                        acquired_bins.add(sensor["mss_range_bin"])
        if empty_room_check:
            reports = [
                v
                for v in self.r.decoder.vital_packets
                if telemetry_start <= v["t"] <= ended
                and v["generation"] == self.result["generation"]
                and v["scene"] == 9
            ]
            summary = dict(
                acquired_bins=sorted(acquired_bins),
                ever_tracker_target=ever_tracker_target,
                heart_reports=sum(v["heart_status"] == "reported" for v in reports),
                breath_reports=sum(v["breath_status"] == "reported" for v in reports),
            )
            self.result["empty_room_check"] = summary
            if any(summary.values()):
                self.finding(
                    "empty_room",
                    "unexpected acquisition or vital report during empty-room check",
                    **summary,
                )
        telemetry = {}
        for kind, stamps in times.items():
            gaps = (
                [
                    stamps[0] - telemetry_start,
                    *[b - a for a, b in zip(stamps, stamps[1:])],
                    ended - stamps[-1],
                ]
                if stamps
                else [ended - telemetry_start]
            )
            telemetry[kind] = dict(
                count=len(stamps),
                max_gap_seconds=max(gaps),
                allowed_gap_seconds=limits[kind],
                fresh=bool(stamps) and max(gaps) <= limits[kind],
            )
        counts = {kind: row["count"] for kind, row in telemetry.items()}
        stream = self.r.decoder.sleep_word_stream
        self.result.update(
            observations=counts,
            telemetry=telemetry,
            slice_transport=dict(
                errors=stream.errors,
                pending=[
                    dict(
                        bank=k[0],
                        epoch=k[1],
                        received_halves=v["count"],
                        complete=v["done"],
                        expected_halves=(stream.sizes[k[0]] + 1) * 2,
                    )
                    for k, v in stream.pending.items()
                ],
            ),
        )
        history_ok = True
        if paired_vitals:
            from .sleep_pair import summarize

            comparison = summarize(pairs, telemetry_start, started, ended)
            if cue is None:
                history_ok = False
                self.finding(
                    "paired_vitals",
                    "no verified quiet capture cue with time for transmission",
                )
            else:
                quiet = [r for r in pairs if cue <= r["t"] <= cue + 120]
                comparison["quiet"] = summarize(quiet, cue, cue, cue + 120)
            self.result["paired_vitals"] = comparison
            self.r.announce("Paired vital results " + json.dumps(comparison))
            if cue is not None:
                try:
                    data, meta = self.r.decoder.quiet_stream.finish()
                    # The last observed dual result preceded the cue by <3s.
                    # Include control retries and transport jitter in the bound.
                    lag = meta["first_frame"] - self.result["last_frame_before_cue"]
                    if not 0 < lag <= 160:
                        raise ValueError(
                            f"quiet IQ starts {lag} frames from last pre-cue snapshot"
                        )
                    output = self.directory / "quiet-iq.bin"
                    with open(
                        output, "xb", opener=lambda p, f: os.open(p, f, 0o600)
                    ) as stream:
                        stream.write(data)
                    self.result["quiet_iq"] = meta
                    if gates:
                        from .sleep_pair import gate_summary

                        gate = gate_summary(
                            gates, meta["first_frame"], meta["last_frame"]
                        )
                        comparison["quiet"]["gate"] = gate
                        self.r.announce("Quiet presence gate " + json.dumps(gate))
                        if not gate["snapshots"]:
                            self.finding(
                                "sleep_gate",
                                "no area checkpoints inside the IQ capture",
                            )
                    elif not use_installed:
                        self.finding(
                            "sleep_gate", "no complete paired area checkpoints"
                        )
                    self.r.announce(
                        f"Verified continuous quiet IQ, frames {meta['first_frame']}–{meta['last_frame']}."
                    )
                except (ValueError, OSError) as error:
                    history_ok = False
                    self.finding("quiet_iq", error)
                else:
                    try:
                        tracked, meta = self.r.decoder.tracker_stream.finish(data)
                        with open(
                            self.directory / "tracker-iq.bin",
                            "xb",
                            opener=lambda p, f: os.open(p, f, 0o600),
                        ) as stream:
                            stream.write(tracked)
                        self.result["tracker_iq"] = meta
                        self.r.announce(
                            f"Verified independent TX1 tracker IQ at bins {meta['bins']}."
                        )
                    except (ValueError, OSError) as error:
                        if pair_on_trigger:
                            history_ok = False
                        self.finding("tracker_iq", error)
            if not comparison["fresh"]:
                history_ok = False
                self.finding("paired_vitals", "stale or discontinuous paired telemetry")
        if vital_history:
            try:
                data, meta = self.r.decoder.vital_stream.finish()
                output = self.directory / "vital-history.bin"
                with open(
                    output, "xb", opener=lambda p, f: os.open(p, f, 0o600)
                ) as stream:
                    stream.write(data)
                self.result["vital_history"] = meta
                self.r.announce(
                    "Verified 864 consecutive frames; saved " + output.name + "."
                )
            except (BenchError, ValueError, OSError) as error:
                history_ok = False
                self.finding("vital_history", error)
        fresh = all(row["fresh"] for row in telemetry.values())
        if not fresh:
            self.finding(
                "telemetry",
                "sleep observation window has missing/stale record types",
                telemetry=telemetry,
            )
        self.result.update(
            findings=self.findings,
            qualification_passed=not self.findings,
            gate_passed=alive and fresh and history_ok,
            failure_exit=5,
        )
        self.save("completed" if alive else "stopped")
        self.r.announce(
            "Sleep session "
            + (
                "completed; sleep remains running."
                if alive
                else "stopped after observed counter stall; retained."
                if use_installed
                else "stopped after observed counter stall; known-good restored."
            )
            + f" Records {counts}; replay results {len(self.result['replay']['records'])}; findings {len(self.findings)}. Log: {self.log}"
        )
        return self.result
