"""Bench step rules. All device effects go through injected transport seams."""

import copy
import time
import hashlib
import os
import json
from pathlib import Path
from .profile import BenchError, check_image, digest, generation_state, write_json
from .reports import (
    Decoder,
    EXPECTED_FPS,
    SCENES,
    ATTRIBUTES,
    frame_tolerance,
    frame_rate,
    timing_report,
)


class Runner:
    def __init__(
        self, profile, api, programmer, artifacts, announce, decoder=None, scratch=None
    ):
        self.profile, self.api, self.programmer, self.artifacts = (
            profile,
            api,
            programmer,
            artifacts,
        )
        self.announce = announce
        self.decoder = decoder or Decoder()
        self.scratch = Path(scratch) if scratch else None

    def freeze(self, data, original, role):
        if self.scratch is None:
            return Path(original)
        self.scratch.mkdir(parents=True, exist_ok=True, mode=0o700)
        sha = hashlib.sha256(data).hexdigest()
        path = self.scratch / (role + "-" + sha + ".bin")
        if path.exists():
            if digest(path) != sha:
                raise BenchError("private immutable image snapshot changed", 5)
        else:
            with open(path, "xb", opener=lambda p, f: os.open(p, f, 0o600)) as stream:
                stream.write(data)
        return path

    async def sleep_session(
        self,
        directory,
        log,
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
        from .sleep_session import SleepSession

        return await SleepSession(self, directory, log).run(
            minutes,
            seated_desk=seated_desk,
            generation=generation,
            empty_room_check=empty_room_check,
            vital_history=vital_history,
            paired_vitals=paired_vitals,
            use_installed=use_installed,
            pair_on_trigger=pair_on_trigger,
        )

    async def status(self, seconds):
        self.announce(
            "Subscribe to ESP32 INFO logs and sensor states; no radar action or programmer access."
        )
        await self.api.connect()
        observed = await self.api.observe(seconds)
        return dict(
            reachable=True,
            device=self.api.info,
            observation=observed,
            capture_counters=dict(self.decoder.capture_counters),
            processed_frame_samples=list(self.decoder.counters),
            latest_dss_status=self.decoder.latest_snapshot,
            release_health_samples=list(self.decoder.health),
            restarts=list(self.decoder.restarts),
            sleep_sensor=self.decoder.sleep_sensor,
            sleep_path=self.decoder.sleep_path,
            note="UART valid-frame counters are transport counts, not processed radar frames. Missing processing telemetry is unavailable, not zero.",
        )

    async def soak(self, seconds, app=None):
        # Verification must not prevent collection of the evidence explaining a
        # missing reply. Fresh DSP mode frames are an independent fallback;
        # cached ESPHome entities are never accepted as mode proof.
        from .reports import mode_observations

        await self.api.connect()
        self.decoder.samples.clear()
        scene = None
        scene_error = None
        method = "passive"
        if app:
            try:
                scene = await self.api.scene()
                method = "scene_query"
            except BenchError as error:
                scene_error = str(error)
                self.announce(
                    "Scene readback unavailable; keep the entire soak and require fresh mode telemetry: "
                    + scene_error
                )
        observation = await self.api.observe(seconds, reconnect=True)
        verified = app is None
        if app:
            if scene is not None:
                verified = 0 <= scene <= 7 if app == "normal" else scene == SCENES[app]
            else:
                frames = [
                    r["frame"]
                    for r in self.decoder.samples
                    if r.get("application", "normal") == app
                ]
                verified = len(frames) >= 2 and frames[-1] > frames[0]
                method = "fresh_dsp_frames" if verified else "unavailable"
        return dict(
            device=self.api.info,
            application=app,
            scene=scene,
            scene_query_error=scene_error,
            mode_verified=verified,
            mode_verification_method=method,
            gate_passed=verified,
            mode_failure=None
            if verified
            else f"Expected {app}, observed scene {scene}; the timing gate may have restored the previous/known-good application. No sleep telemetry can be inferred from this run.",
            failure_exit=4 if scene_error else 5,
            observation=observation,
            mode_reports=mode_observations(self.decoder, app),
            restarts=list(self.decoder.restarts),
            sleep_sensor=self.decoder.sleep_sensor,
            sleep_path=self.decoder.sleep_path,
            sleep_details=list(self.decoder.sleep_details),
            capture_counters=dict(self.decoder.capture_counters),
            processed_frame_samples=len(self.decoder.counters),
            restart_observability="counter resets only when processing telemetry is available; disconnects recorded separately",
        )

    async def flash(self, image, *, force=False, restored=False):
        known = self.profile.known_good_bytes()
        image = Path(image)
        candidate = image.read_bytes()
        if (
            restored
            and hashlib.sha256(candidate).hexdigest() != self.profile.known_good_sha256
        ):
            raise BenchError("restore bytes differ from the pinned known-good image", 5)
        changed = check_image(candidate, known, force)
        image = self.freeze(candidate, image, "flash")
        self.announce(
            f"Hold radar RESET via ESP32; flashrom WRITE+VERIFY all 8 MiB from {image}; release RESET only after verification. "
            f"Boot/settings differences forced: {changed or 'none'}. Failure leaves radar held; run bench restore."
        )
        await self.api.connect()
        self.api.require("hold_radar_reset", "reset_radar")
        await self.api.hold(True)
        try:
            await self.programmer.write_verified(image)
        except BaseException:
            self.announce(
                "Programmer failed: RESET remains held. Restore the pinned known-good image before releasing it."
            )
            raise
        await self.api.hold(False)
        if restored:
            self.announce(
                "Request reset_radar to clear ESP32 recovery-session flags and restart the verified known-good image."
            )
            await self.api.reset_context()
        state = generation_state(candidate)
        self.remember_generation(state["current"])
        return dict(
            image_sha256=digest(image),
            verified=True,
            reset_released=True,
            forced_regions=changed,
            recovery_reset_requested=restored,
            generation_state=state,
        )

    async def restore(self):
        self.profile.known_good_bytes()
        self.announce(
            "Restore the pinned known-good full image, including settings/journal; no candidate is promoted automatically."
        )
        return await self.flash(self.profile.known_good, restored=True)

    def remember_generation(self, current):
        self.announce(
            f"Update private profile generation cache: previous={current}, next={current + 1}."
        )
        self.profile = self.profile.record_generation(current)

    async def read_generation(self, directory, *, releases_only=False):
        # STATUS reports the running image, not torn/retired journal records.
        # Only a physical read proves the next unused append slot without
        # changing the shipped loader/ESP32 protocol.
        directory = Path(directory)
        index = 1
        while (directory / f"generation-{index}.bin").exists():
            index += 1
        image = directory / f"generation-{index}.bin"
        self.announce(
            "Hold radar RESET; READ "
            + ("journal and both release banks" if releases_only else "full flash")
            + " for the authoritative generation journal; release/reset afterwards. No flash write."
        )
        await self.api.hold(True)
        try:
            if releases_only:
                await self.programmer.read_releases(image)
            else:
                await self.programmer.read(image)
        finally:
            await self.api.hold(False)
            await self.api.reset_context()
        state = generation_state(image.read_bytes())
        self.remember_generation(state["current"])
        state["readback"] = str(image)
        return state

    async def select_scene(self, value, previous=None):
        # MSS clears sleep_enabled only through normal3/5. Otherwise its getter
        # still reports9 after a request for fall/another normal selector.
        if value not in (SCENES["normal"], 5, SCENES["sleep"]) and previous in (
            None,
            SCENES["sleep"],
        ):
            await self.api.scene(SCENES["normal"])
        return await self.api.scene(value)

    async def release(
        self,
        directory,
        generation=None,
        *,
        app="normal",
        timing=False,
        adc=False,
        seated_desk=False,
        diagnostic_session=False,
        empty_room_check=False,
        vital_history=False,
        paired_vitals=False,
    ):
        if seated_desk and app != "sleep":
            raise BenchError("--seated-desk requires --app sleep", 2)
        if generation is not None and not 1 <= generation <= 2048:
            raise BenchError("generation must be 1..2048", 2)
        requested_generation = generation
        self.profile.known_good_bytes()
        await self.artifacts.preflight(bundle=True)
        if diagnostic_session:
            self.announce(
                "Before the TI build: check the ARM diagnostic sender against the IWR6843 register map (30-second bound)."
            )
            await self.artifacts.sleep_sources_preflight()
        self.announce(
            "Build locally through project.py and pack the selected application; other applications/BSS/model retained from the profile bundle."
        )
        extras = {"empty_room_check": True} if empty_room_check else {}
        if vital_history:
            extras["vital_history"] = True
        if paired_vitals:
            extras["paired_vitals"] = True
        cores = await self.artifacts.build(
            Path(directory) / "build", app=app, timing=timing, adc=adc, **extras
        )
        bundle = await self.artifacts.release_bundle(
            cores, Path(directory) / "application.bundle", app
        )
        self.announce(
            f"Upload/arm the next unused generation with at most {self.profile.retries} attempts; reset into loader for a failed upload. "
            "If the loader does not answer, WRITE+VERIFY the pinned full backup, then choose its next unused generation. "
            "Start the ESP32 trial; it resets, verifies advancing health, confirms or rolls back. "
            "A successful timing/release command leaves that confirmed application running."
        )
        await self.api.connect()
        self.api.require("request_radar_scene")
        previous_override = None
        if seated_desk and not diagnostic_session:
            self.api.require("configure_sleep_desk", "request_sleep_setting")
            previous_override = await self.api.sleep_desk()
        elif (
            app == "sleep"
            and not diagnostic_session
            and "configure_sleep_desk" in getattr(self.api, "services", {})
        ):
            previous_override = await self.api.sleep_desk()
            if previous_override:
                self.announce(
                    "Sleep without --seated-desk: disable the prior RAM orientation override; retain saved radar settings."
                )
                await self.api.sleep_desk(False)
        try:
            previous_scene = await self.api.scene()
        except BenchError as error:
            if error.code != 4 and str(error) != "ESP32 rejected scene request":
                raise
            self.announce(
                "Prior app scene is unavailable; require a fresh bounded source-loader probe before uploading. Prior scene remains unknown; verification failure will restore the pinned whole image."
            )
            previous_scene = None
        if previous_scene is not None and not 0 <= previous_scene <= 9:
            raise BenchError("unsupported previous scene; refusing mode change", 5)
        self.api.require(
            "upload_radar_release",
            "start_radar_trial",
            "open_radar_recovery",
            "hold_radar_reset",
            "reset_radar",
        )
        restored = False
        if diagnostic_session:
            import asyncio

            try:
                state = await asyncio.wait_for(self.read_generation(directory), 60)
            except asyncio.TimeoutError:
                raise BenchError(
                    "initial generation readback exceeded60seconds; no upload or collection attempted",
                    5,
                ) from None
        else:
            state = await self.read_generation(directory)

        def choose_generation():
            selected = (
                state["next"] if requested_generation is None else requested_generation
            )
            if selected != state["next"]:
                raise BenchError(
                    f"generation {selected} not equal to current+1 ({state['current']}+1={state['next']}); no upload attempted",
                    2,
                )
            if selected > 2048:
                raise BenchError(
                    "loader journal exhausted at generation2048; inspect/restore an explicit known-good image",
                    5,
                )
            self.api.current_generation = state["current"]
            return selected, state["confirmed"]

        generation, previous = choose_generation()
        last_error = None

        async def restore_to_loader():
            nonlocal state, restored, generation, previous
            await self.restore()
            state = generation_state(self.profile.known_good_bytes())
            generation, previous = choose_generation()
            restored = True
            await self.api.probe()

        self.announce(
            f"Journal current={state['current']}; upload generation={generation}, rollback generation={previous}. Enter source-loader recovery."
        )
        try:
            await self.api.probe()
        except BenchError:
            await restore_to_loader()
        for attempt in range(self.profile.retries):
            try:
                await self.api.upload(bundle, generation)
                break
            except BenchError as error:
                last_error = str(error)
                self.announce(
                    f"Upload attempt {attempt + 1} failed: {error}. Request reset-into-loader recovery probe (bounded)."
                )
                try:
                    await self.api.probe()
                except BenchError:
                    await restore_to_loader()
                    await self.api.upload(bundle, generation)
                    break
                if attempt + 1 == self.profile.retries:
                    error = BenchError(
                        "loader upload retry limit reached after a successful probe: "
                        + last_error
                    )
                    error.loader_failure = True
                    raise error
                state = await self.read_generation(directory)
                generation, previous = choose_generation()
                await self.api.probe()
        self.decoder.begin_boot()
        # Installation is a prerequisite, never a diagnostic soft finding.
        # ROLLED_BACK means the old image resumed after the candidate failed.
        try:
            await self.api.trial(generation, previous)
        except BenchError as error:
            failure = BenchError(
                f"installation aborted: generation {generation} was not confirmed; "
                f"previous generation {previous} may still be running: {error}",
                5,
            )
            failure.details = dict(
                application=app,
                generation=generation,
                confirmed=False,
                health_samples=list(self.decoder.health),
                collection_started=False,
            )
            raise failure from None
        health = [
            sample
            for sample in self.decoder.health
            if sample["generation"] == generation
        ]
        confirmed = any(
            sample["command"] == 2 and sample["frames"] > 0 for sample in health
        )
        if not confirmed:
            raise BenchError(
                "trial log lacked matching confirmation reply; outcome unverified", 5
            )
        if confirmed:
            self.remember_generation(generation)
        if diagnostic_session:
            return dict(
                application=app,
                generation=generation,
                previous_generation=previous,
                confirmed=confirmed,
                restored_known_good=restored,
                generation_state=state,
                memory=cores["memory"],
                bundle_sha256=digest(bundle),
                bundle_path=str(bundle),
                confirmed_at=getattr(self.api, "clock", time.monotonic)(),
            )
        desired = (
            previous_scene
            if app == "normal" and previous_scene is not None and previous_scene <= 7
            else SCENES[app]
        )
        # host_link.h / loader scene contract: retain an existing normal selector.
        changed = previous_scene != desired
        phases = []
        settings = []
        phase = "selected_application"

        def checkpoint(name, **values):
            item = copy.deepcopy(dict(phase=name, **values))
            phases.append(item)
            write_json(
                Path(directory) / "release-phases.json",
                dict(
                    confirmed=True,
                    generation=generation,
                    application=app,
                    phases=phases,
                    settings=settings,
                ),
            )
            return item

        def diagnostics():
            return dict(
                health_samples=list(self.decoder.health),
                sleep_sensor=self.decoder.sleep_sensor,
                sleep_path=self.decoder.sleep_path,
                dss=self.decoder.latest_snapshot,
                health_requests=getattr(self.api, "last_health_requests", []),
            )

        try:
            if changed:
                await self.select_scene(desired, previous_scene)
            actual_scene = await self.api.scene()
            if actual_scene != desired:
                raise BenchError("selected application scene was not verified", 5)

            async def verify_health(phase):
                self.announce(
                    "Verify "
                    + phase
                    + ": bounded post-scene health window; require at least sixty steady seconds."
                )
                self.decoder.health.clear()
                checkpoint(phase, status="started", **diagnostics())
                rate = None
                try:
                    method = await self.api.health_window(generation, seconds=60)
                    self.announce("Health method for " + phase + ": " + str(method))
                    samples = [
                        sample
                        for sample in self.decoder.health
                        if sample["generation"] == generation and sample["command"] == 1
                    ]
                    rate = frame_rate(
                        samples,
                        EXPECTED_FPS[app],
                        frame_tolerance(app, self.profile.fps_tolerance),
                        startup=True,
                    )
                    rate.update(
                        method=method,
                        phase=phase,
                        status_timeouts=sum(
                            x.get("status") == "timeout"
                            for x in getattr(self.api, "last_health_requests", [])
                        ),
                    )
                    if rate["seconds"] < 60 or not rate["passed"]:
                        reason = (
                            "startup not established"
                            if not rate["startup_ready"]
                            else "steady window shorter than sixty seconds"
                            if rate["seconds"] < 60
                            else "steady rate outside tolerance"
                        )
                        raise BenchError(
                            "confirmed release frame rate outside profile tolerance: "
                            + reason,
                            5,
                        )
                except BenchError as error:
                    if rate is None:
                        partial = [
                            x
                            for x in self.decoder.health
                            if x["generation"] == generation and x["command"] == 1
                        ]
                        try:
                            rate = frame_rate(
                                partial,
                                EXPECTED_FPS[app],
                                frame_tolerance(app, self.profile.fps_tolerance),
                                startup=True,
                            )
                        except BenchError:
                            pass
                        if rate is not None:
                            rate.update(phase=phase, window_complete=False)
                    error.details = dict(
                        confirmed=True,
                        generation=generation,
                        phase=phase,
                        frame_rate=rate,
                        restored_known_good=restored,
                        **diagnostics(),
                    )
                    checkpoint(
                        phase,
                        status="failed",
                        error=str(error),
                        frame_rate=rate,
                        **diagnostics(),
                    )
                    raise
                checkpoint(phase, status="passed", frame_rate=rate, **diagnostics())
                return rate

            before_settings = (
                await verify_health("before_settings") if seated_desk else None
            )
            if seated_desk:
                # Trial just reset the application: never run bed-learning0113.
                self.announce(
                    "Apply the explicit seated-desk session: RAM angle90/orientation0 override; fixed centered200cm bed/settings, each ACK0; no bed learning. Full restore is required to recover all original settings."
                )

                async def setting_step(name, operation):
                    nonlocal phase
                    phase = "setting_" + name.lower()
                    item = dict(name=name, status="pending")
                    settings.append(item)
                    checkpoint(phase, status="started", **diagnostics())
                    clock = getattr(self.api, "clock", time.monotonic)
                    started = clock()
                    reply = await operation()
                    item.update(
                        status="acknowledged",
                        ack_seconds=clock() - started,
                        reply=reply,
                    )
                    checkpoint(phase, status="acknowledged", **diagnostics())
                    self.announce(
                        name
                        + " ACK in "
                        + format(item["ack_seconds"], ".3f")
                        + "s; sample release health."
                    )
                    self.decoder.health.clear()
                    item["health_method"] = await self.api.health_window(
                        generation, seconds=0
                    )
                    item["health"] = copy.deepcopy(diagnostics())
                    checkpoint(phase, status="passed", **diagnostics())

                await setting_step("RAM_ORIENTATION", lambda: self.api.sleep_desk(True))
                for name in (
                    "INSTALLATION_ORIENTATION",
                    "SENSOR_ORIENTATION",
                    "INSTALLATION_ANGLE",
                    "SLEEP_ZONE_MOUNT",
                    "SLEEP_ZONE_SIZE",
                    "ROOM_PLACEMENT",
                    "TARGETS_ENABLED",
                ):
                    attribute = ATTRIBUTES["FP2_ATTR_" + name]
                    await setting_step(name, lambda: self.api.sleep_setting(attribute))
            phase = "after_settings" if seated_desk else "selected_application"
            rate = await verify_health(phase)
            return dict(
                application=app,
                scene=actual_scene,
                previous_scene=previous_scene,
                seated_desk=seated_desk,
                previous_override=previous_override,
                settings=settings,
                phases=phases,
                before_settings_frame_rate=before_settings,
                sleep_sensor=self.decoder.sleep_sensor,
                sleep_path=self.decoder.sleep_path,
                generation=generation,
                previous_generation=previous,
                restored_known_good=restored,
                bundle_sha256=digest(bundle),
                memory=cores["memory"],
                confirmed=True,
                frame_rate=rate,
            )
        except BaseException as error:
            # Freeze evidence before any mandatory recovery changes the scene.
            if isinstance(error, BenchError):
                prior = getattr(error, "details", {})
                if not prior:
                    checkpoint(
                        phase, status="failed", error=str(error), **diagnostics()
                    )
                error.details = copy.deepcopy(
                    dict(
                        confirmed=True,
                        generation=generation,
                        phase=phase,
                        **diagnostics(),
                    )
                    | prior
                    | dict(phases=phases, settings=settings)
                )
            if changed or previous_override is not None:
                try:
                    if previous_scene is None:
                        await self.restore()
                    else:
                        await self.select_scene(previous_scene)
                        if previous_override is not None:
                            await self.api.sleep_desk(previous_override)
                except BaseException as restore_error:
                    failed = BenchError(
                        "application verification failed and prior mode could not be restored; use bench restore: "
                        + str(restore_error),
                        5,
                    )
                    failed.details = copy.deepcopy(
                        getattr(
                            error, "details", dict(phases=phases, settings=settings)
                        )
                    )
                    failed.details["recovery_error"] = str(restore_error)
                    raise failed from error
            raise

    async def timing(
        self,
        directory,
        generation,
        seconds,
        *,
        adc=False,
        app="normal",
        seated_desk=False,
        keep_on_margin_failure=False,
        keep_for_diagnostics=False,
    ):
        if seconds < 5:
            raise BenchError("timing observation must span at least five seconds", 2)
        result = await self.release(
            directory,
            generation,
            app=app,
            timing=True,
            adc=adc,
            seated_desk=seated_desk,
        )
        self.announce(
            f"Observe {app} stage snapshots for {seconds:g} seconds; no further radar changes."
        )

        async def restore_previous():
            if result["previous_scene"] is None:
                await self.restore()
                result["restored_known_good_on_failure"] = True
            elif result["scene"] != result["previous_scene"]:
                await self.select_scene(result["previous_scene"], result["scene"])
                result["restored_previous_scene"] = True
            if (
                result["previous_scene"] is not None
                and result.get("previous_override") is not None
            ):
                await self.api.sleep_desk(result["previous_override"])

        try:
            self.decoder.samples.clear()
            self.decoder.counters.clear()
            observed = await self.api.observe(seconds) or {}
            report = timing_report(self.decoder, adc=adc, app=app)
            report["frame_rate"] = frame_rate(
                list(self.decoder.counters),
                EXPECTED_FPS[app],
                frame_tolerance(app, self.profile.fps_tolerance),
            )
            if report["frame_rate"]["seconds"] < 5:
                raise BenchError(
                    "steady timing frame-rate observations span less than five seconds",
                    5,
                )
        except BaseException as error:
            try:
                await restore_previous()
            except BaseException as restore_error:
                raise BenchError(
                    "timing failed and prior mode could not be restored; use bench restore: "
                    + str(restore_error),
                    5,
                ) from error
            raise
        if observed.get("ended_at") is not None:
            latest = max((r["t"] for r in self.decoder.counters), default=float("-inf"))
            report["telemetry_tail_age_seconds"] = observed["ended_at"] - latest
            report["telemetry_fresh"] = report["telemetry_tail_age_seconds"] <= max(
                5, 2.1 * 1.103
            )
        else:
            report["telemetry_fresh"] = (
                True  # Explicit offline adapter without a real clock.
            )
        result["timing"] = report
        unsafe = (
            not report["telemetry_fresh"]
            or not report["budget_passed"]
            or bool(report["faults"])
            or not report.get("cache_passed", True)
            or not report.get("acquisition_passed", True)
            or not report["frame_rate"]["passed"]
        )
        caps_failed = not report["caps_passed"]
        margin_failed = not report.get("margin_passed", True)
        if (
            unsafe
            or (caps_failed and not keep_for_diagnostics)
            or (margin_failed and not (keep_on_margin_failure or keep_for_diagnostics))
        ):
            await restore_previous()
            result["application_retained"] = False
            result["restoration_reason"] = (
                "hard health check failed"
                if unsafe
                else "detection cap or timing margin failed"
            )
            self.announce(
                "Timing failed and the prior/known-good application was restored; a following sleep soak will NOT observe this sleep release."
            )
        elif keep_for_diagnostics and (caps_failed or margin_failed):
            result["retained_for_diagnostics"] = True
            result["application_retained"] = True
            self.announce(
                "Retain the confirmed app for diagnostics despite margin/detection-cap failure; qualification still fails (exit5). Hard health checks passed."
            )
        elif not report.get("margin_passed", True):
            self.announce(
                "Only the 25% headroom target failed: retain the healthy confirmed app for observation as requested; qualification still fails (exit5)."
            )
            result["retained_on_margin_failure"] = True
            result["application_retained"] = True
        else:
            result["application_retained"] = True
        return result

    def session(self, path):
        data = json.loads(Path(path).read_text())
        if data.get("version") != 1 or data.get("device") != self.profile.fingerprint():
            raise BenchError(
                "capture session belongs to another device/profile or schema", 5
            )
        if data["known_good_sha256"] != self.profile.known_good_sha256:
            raise BenchError(
                "capture session known-good digest differs from the profile; refusing restore",
                5,
            )
        return data

    async def capture_adopt(self, directory, session_path):
        from .capture import adopted_session

        session_path = Path(session_path)
        if session_path.exists():
            raise BenchError("capture session already exists; use collect", 5)
        self.announce(
            "Offline adoption only: validate pinned backup/prepared capture image and bind their identities to this device; no reset, flash, build or API access."
        )
        state = adopted_session(self.profile, Path(directory))
        write_json(session_path, state)
        return dict(
            session=str(session_path),
            phase=state["phase"],
            image_sha256=state["image_sha256"],
            source_revision=state["source_revision"],
            device_access=False,
        )

    async def capture_start(self, directory, session_path, seconds):
        session_path = Path(session_path)
        if session_path.exists():
            raise BenchError(
                "capture session already exists; collect it instead of reflashing", 5
            )
        self.profile.known_good_bytes()
        await self.artifacts.preflight()
        self.announce(
            "Build capture cores and prepare a normal-only full image; preserve boot-critical regions and reclaim ONLY the existing capture extents."
        )
        image, memory = await self.artifacts.capture(directory)
        check_image(image.read_bytes(), self.profile.known_good_bytes())
        state = dict(
            version=1,
            device=self.profile.fingerprint(),
            known_good_sha256=self.profile.known_good_sha256,
            phase="prepared",
            image=str(image.resolve()),
            image_sha256=digest(image),
            memory=memory,
            output=str(Path(directory).resolve()),
        )
        write_json(session_path, state)
        self.announce(
            f"Persist {session_path}; WRITE+VERIFY capture image under RESET, then release. "
            "It confirms its normal-only capture boot after two processed frames so reset can resume appending. Leave it running until collect; full restore is mandatory."
        )
        # Checkpoint before a destructive operation, so interruption can be resumed.
        state["phase"] = "installing"
        write_json(session_path, state)
        try:
            await self.flash(image)
            state["phase"] = "capturing"
            write_json(session_path, state)
            await self.api.observe(seconds)
        except BaseException:
            state["phase"] = "start_failed"
            write_json(session_path, state)
            # Full image programming failure deliberately leaves reset held.
            raise
        return dict(
            session=str(session_path),
            phase=state["phase"],
            memory=memory,
            observed_capture_fields=self.decoder.capture,
            next="bench capture collect --session " + str(session_path),
        )

    async def capture_collect(self, session_path, *, allow_incomplete=False):
        state = self.session(session_path)
        await self.artifacts.replay_preflight()
        output = Path(state["output"])
        image = output / "collected.bin"
        self.announce(
            "Hold RESET; read all flash into the private session; always WRITE+VERIFY the pinned backup and release RESET after readback. "
            "Then extract complete records and replay points/messages. Retry collect after a replay failure uses saved bytes, not hardware."
        )
        if state["phase"] != "restored":
            known = self.profile.known_good_bytes()
            restore_image = self.freeze(known, self.profile.known_good, "restore")
            await self.api.connect()
            self.api.require("hold_radar_reset", "reset_radar")
            await self.api.hold(True)
            try:
                state["phase"] = "collecting_reset_held"
                write_json(session_path, state)
                if "readback_sha256" not in state:
                    if image.exists():
                        raise BenchError(
                            "uncheckpointed readback exists; preserve it and inspect before retrying collect",
                            5,
                        )
                    await self.programmer.read(image)
                    state["readback_sha256"] = digest(image)
                    write_json(session_path, state)
                elif not image.exists() or digest(image) != state["readback_sha256"]:
                    raise BenchError(
                        "saved flash readback differs from its capture checkpoint", 5
                    )
                if state.get("adopted"):
                    from .capture import validate_readback

                    try:
                        validate_readback(known, state, image.read_bytes())
                    except BenchError as error:
                        state["image_validation_error"] = str(error)
                        write_json(session_path, state)
                        raise
                    state["readback_matches_prepared"] = True
                    write_json(session_path, state)
            finally:
                # Restore even if readback, its size check or checkpoint failed.
                verified = released = False
                try:
                    await self.programmer.write_verified(restore_image)
                    verified = True
                    await self.api.hold(False)
                    released = True
                    self.announce(
                        "Request reset_radar after verified restore to clear ESP32 recovery-session flags."
                    )
                    await self.api.reset_context()
                    state["phase"] = "restored"
                    write_json(session_path, state)
                except BaseException:
                    state["phase"] = (
                        "restore_verified_restart_unverified"
                        if released
                        else "restore_verified_release_unverified"
                        if verified
                        else "restore_failed_reset_held"
                    )
                    write_json(session_path, state)
                    self.announce(
                        (
                            "Restore/RESET release verified but restart is unverified."
                            if released
                            else "Restore verified but RESET release is unverified."
                            if verified
                            else "Restore failed: RESET remains held."
                        )
                        + " Retry bench restore with this profile. Preserve all readback files."
                    )
                    raise
        if state.get("adopted") and not state.get("readback_matches_prepared"):
            raise BenchError(
                "adopted readback did not match the prepared image; backup restored; preserve dump for inspection",
                5,
            )
        if not image.exists() or digest(image) != state.get("readback_sha256"):
            raise BenchError(
                "no verified checkpointed flash readback available; device has been restored",
                5,
            )
        # A fresh extraction directory makes retry safe after a partial exporter failure.
        attempt = state.get("extractions", 0) + 1
        recordings = output / f"recordings-{attempt:03d}"
        state["extractions"] = attempt
        write_json(session_path, state)
        found = await self.artifacts.extract(
            image, recordings, allow_incomplete=allow_incomplete
        )
        state["recordings"] = found
        state["replay_verified"] = True
        write_json(session_path, state)
        return dict(
            session=str(session_path),
            phase=state["phase"],
            readback_sha256=state["readback_sha256"],
            recordings=found,
            replay_verified=True,
        )
