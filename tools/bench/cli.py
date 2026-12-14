"""Explicit profiles, plans and machine-readable outcomes for the bench commands."""

import argparse
import asyncio
import contextlib
import fcntl
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import time
import uuid
from .profile import BenchError, Profile, ROOT, write_json
from .reports import Decoder, EXPECTED_FPS, frame_tolerance, print_timing


def duration(value):
    value = float(value)
    if not math.isfinite(value) or not 1 <= value <= 604800:
        raise argparse.ArgumentTypeError("duration must be 1..604800 finite seconds")
    return value


def add_parser(sub):
    p = sub.add_parser(
        "bench",
        help="Run explicit-device bench actions with a private profile",
        description="Explicit-device unattended bench. No discovery, unbounded waits or implicit image promotion.",
    )
    p.add_argument("--device", help="private JSON device profile, not a host name")
    p.add_argument(
        "--dry-run",
        action="store_true",
        help="plan only: no builds, keys, API or programmer access",
    )
    p.add_argument(
        "--run-dir", help="fresh private output directory under this worktree .tools/"
    )
    p.add_argument(
        "--output", help="write the final machine-readable JSON here as well as stdout"
    )
    actions = p.add_subparsers(dest="bench_action", required=True)
    for name in (
        "status",
        "flash",
        "restore",
        "release",
        "timing",
        "capture",
        "soak",
        "known-good",
        "sleep-session",
    ):
        a = actions.add_parser(name)
        a.add_argument("--dry-run", action="store_true", default=argparse.SUPPRESS)
        for option in ("device", "run-dir", "output"):
            a.add_argument("--" + option, default=argparse.SUPPRESS)
        if name == "status":
            a.add_argument("--seconds", type=duration, default=10.0)
        elif name == "flash":
            a.add_argument("image")
            a.add_argument("--force", action="store_true")
        elif name == "sleep-session":
            a.set_defaults(app="sleep")
            a.add_argument(
                "--minutes",
                type=duration,
                default=None,
                help="collect 1..10080 minutes after readiness; default3",
            )
            a.add_argument(
                "--empty-room-check",
                action="store_true",
                help="unoccupied test (default one minute); capture bin 11 and flag acquired tracks or reported rates",
            )
            a.add_argument(
                "--use-installed",
                action="store_true",
                help="reboot and verify the confirmed sleep image without a firmware build, upload or trial",
            )
            a.add_argument(
                "--pair-on-trigger",
                type=Path,
                metavar="FILE",
                help="implies --paired-vitals. After READY wait up to --minutes for a new file, then capture and drain IQ automatically",
            )
            a.add_argument(
                "--paired-vitals",
                action="store_true",
                help="sleep reports on UART plus simultaneous cardiac estimates and two minutes of continuous quiet IQ",
            )
            a.add_argument(
                "--vital-history",
                action="store_true",
                help="capture the first 864 frame inputs for offline analysis",
            )
            a.add_argument(
                "--generation",
                type=int,
                help="override automatic journal current+1; a mismatch is refused",
            )
            a.add_argument("--seated-desk", action="store_true")
        elif name in ("release", "timing"):
            a.add_argument(
                "--generation",
                type=int,
                help="explicit unused generation; default reads device journal and chooses current+1",
            )
            a.add_argument("--app", choices=list(EXPECTED_FPS), default="normal")
            a.add_argument(
                "--seated-desk",
                action="store_true",
                help="sleep only: acknowledged centered200cm bed and RAM orientation override after trial reset; no learning",
            )
            if name == "timing":
                a.add_argument("--seconds", type=duration, default=60.0)
                a.add_argument(
                    "--adc",
                    action="store_true",
                    help="also instrument per-chirp/RX maxima (may require more L2)",
                )
                a.add_argument(
                    "--keep-on-margin-failure",
                    action="store_true",
                    help="retain a healthy confirmed app when only the 25 percent headroom target fails; gate still fails",
                )
                a.add_argument(
                    "--keep-for-diagnostics",
                    action="store_true",
                    help="retain a confirmed app on margin/detection-cap failure only; hard deadline, faults, acquisition and telemetry checks still restore; gate still fails",
                )
        elif name == "capture":
            ca = a.add_subparsers(dest="capture_action", required=True)
            for operation in ("start", "collect", "adopt"):
                c = ca.add_parser(operation)
                c.add_argument(
                    "--session",
                    required=True,
                    help="private persistent JSON checkpoint",
                )
                c.add_argument(
                    "--dry-run", action="store_true", default=argparse.SUPPRESS
                )
                for option in ("device", "run-dir", "output"):
                    c.add_argument("--" + option, default=argparse.SUPPRESS)
                if operation == "start":
                    c.add_argument("--seconds", type=duration, default=20.0)
                elif operation == "collect":
                    c.add_argument(
                        "--allow-incomplete",
                        action="store_true",
                        help="ignore a torn final slot; CRC failures remain fatal",
                    )
        elif name == "soak":
            a.add_argument(
                "--app",
                choices=list(EXPECTED_FPS),
                help="verify the expected mode; omit for passive observation",
            )
            a.add_argument("--duration", type=duration, required=True)
            a.add_argument(
                "--log",
                help="fresh private NDJSON observation file; defaults to RUN/events.ndjson",
            )
    return p


def plan(args, profile):
    name = args.bench_action
    steps = {
        "status": [
            "Connect to explicit ESP32; subscribe to INFO logs and all sensor states for the requested interval. No radar action."
        ],
        "soak": [
            "Connect and log timestamped observations with bounded reconnects. Without --app this is passive; --app also queries/verifies the scene."
        ],
        "known-good": [
            "Offline: verify pinned backup size/SHA-256; never overwrite or automatically promote it."
        ],
        "sleep-session": [
            "Before TI compilation: ARM diagnostic MMIO guard (30s bound). Then build and fit sleep before building retained apps or device access.",
            "Hold RESET and READ flash journal; release/reset; choose current+1 (never cached profile guesses). Upload, trial/confirm, select only scene9.",
            "ABORT on failed trial or mismatched generation. Within60seconds after confirmation: hold RESET, READ the confirmed bank and verify its SHA-256 against the uploaded bundle; release/reset; require fresh matching-generation STATUS, scene9, observation, path and complete IQ before starting collection.",
            "Share at most24seconds across desk operations; up to3 ACK attempts of at most1.25seconds including action time, preserving12seconds for telemetry. Missing ACKs are explicit findings; continue remaining writes without restoring or leaving scene9.",
            "Record the requested minutes, replay complete sleep slices from the verified boot, print summary and leave sleep running. Only observed non-advancing counters for30seconds or loader failure may restore.",
            "Atomically update the private profile previous/next generation after flash readback, verified restore and confirmation.",
        ],
        "flash": [
            "Validate 8-MiB candidate and pinned backup; refuse boot/settings differences unless --force.",
            "Request and verify radar RESET held; flashrom WRITE then explicit VERIFY; release only after success. Failure leaves RESET held.",
        ],
        "restore": [
            "Verify pinned known-good image; hold RESET; WRITE+VERIFY all 8 MiB including settings/journal; release RESET; request reset_radar to clear ESP32 recovery flags."
        ],
        "release": [
            "Build selected application with project.py; retain other applications/BSS/model; validate release slots.",
            "Upload with bounded retries; reset/probe loader after failure. If probe fails, restore pinned recovery baseline and read its next unused generation.",
            "Start ESP32 trial/reset; await matching health/confirmation and expected frame rate. Leave confirmed release running.",
        ],
        "timing": [
            "Build selected application defaults with FP2_RADAR_BENCH; preserve product mode/layout (normal uses bench layout); all code L2; fail if it does not fit.",
            "Build MSS relay using linked telemetry address; run release/recovery/trial steps (full restore possible).",
            "Collect complete named timing snapshots; gate frame budget, cap violations, faults and frame rate. Leave timing release running.",
        ],
        "capture": [
            "adopt: offline validation/checkpoint of the profile’s pinned, already-installed capture image; no reset, flash, build or API.",
            "start: build and prepare normal-only capture full image; checkpoint; hold RESET and WRITE+VERIFY; release and monitor.",
            "collect: use device-bound checkpoint; hold RESET and read full flash, restore pinned image even if read/extraction fails; release/reset restored radar to clear ESP32 recovery flags.",
            "Extract and replay complete records after restore; a replay retry uses saved readback without hardware.",
        ],
    }[name]
    if name == "capture":
        steps = {
            "adopt": [
                "Offline only: verify pinned backup/prepared capture image and write a device-bound checkpoint; no API, reset, build or programmer access."
            ],
            "start": [
                "Build/prepare a new capture image, checkpoint, hold RESET and WRITE+VERIFY; release and monitor. Existing pending captures would be replaced."
            ],
            "collect": [
                "Hold RESET and read the complete flash; verify an adopted image against its pinned normal package.",
                "Always WRITE+VERIFY the known-good backup, release/reset the restored radar, then extract/replay saved records.",
            ],
        }[args.capture_action]
    if name in ("flash", "restore", "release", "timing") or (
        name == "capture" and args.capture_action != "adopt"
    ):
        steps = [
            *steps,
            "Update private profile previous_generation/next_generation from verified flash/readback or confirmation; cached values never override the device journal.",
        ]
    app = getattr(args, "app", "normal")
    if getattr(args, "seated_desk", False) and app != "sleep":
        raise BenchError("--seated-desk requires --app sleep", 2)
    if app == "sleep" and getattr(args, "adc", False):
        raise BenchError("sleep HWA acquisition is not measured by DSS ADC timers", 2)
    if name == "timing" and args.seconds < 5:
        raise BenchError("timing requires at least five seconds", 2)
    if name == "sleep-session" and args.use_installed:
        if args.generation is not None or args.empty_room_check or args.vital_history:
            raise BenchError(
                "--use-installed reuses the confirmed sleep release without generation, empty-room or history options",
                2,
            )
        steps = [
            "Within 60s connect, hold RESET and READ journal and banks, reboot once to clear single-use IQ, update private generation cache. No radar build, upload, trial, flash write or automatic restore.",
            "Accept the confirmed generation, record its bank SHA-256 without claiming a tree match. Require advancing STATUS, existing scene 9 and fresh sleep diagnostics. Reapply and check the desk preset if requested. Leave sleep running.",
        ]
    if name == "sleep-session" and args.pair_on_trigger:
        if not args.pair_on_trigger.parent.is_dir() or os.path.lexists(
            args.pair_on_trigger
        ):
            raise BenchError("trigger must be a new file in an existing directory", 2)
        steps.append(
            f"After READY wait up to {args.minutes:g} minutes for {args.pair_on_trigger}. Capture on creation, score 120s and collect for 150–600s after PAIRED until both IQ streams verify."
        )
    if name == "sleep-session" and args.paired_vitals:
        if (
            not args.seated_desk
            or (not args.pair_on_trigger and args.minutes < 15)
            or args.empty_room_check
            or args.vital_history
        ):
            raise BenchError(
                "--paired-vitals requires --seated-desk, at least 15 minutes unless triggered, and no separate history or empty-room option",
                2,
            )
        if not args.use_installed:
            steps.append(
                "Before READY verify a complete paired sleep area checkpoint. Record variation, threshold, counters and the lock release branch in sleep_gate events."
            )
        steps.append(
            "Send vendor-format rates to the ESP32 and record both estimators for the entire session. At PAIRED reassert the existing desk mounting setting to capture 1728 consecutive IQ frames. This diagnostic release stays installed until replaced."
        )
    if name == "sleep-session" and args.vital_history:
        if not args.seated_desk or args.minutes < 12 or args.empty_room_check:
            raise BenchError(
                "--vital-history requires --seated-desk, at least 12 minutes and no empty-room option",
                2,
            )
        steps.append(
            "Record the first 864 frames from verified reboot in RAM. Transmit private IQ and tracker features during collection and save them for offline analysis."
        )
    if name == "sleep-session" and args.empty_room_check:
        steps.insert(
            0,
            f"Collect for {args.minutes:g} minutes. Use bin 11 IQ and phase telemetry for the unoccupied check. Flag unexpected tracks or reported rates.",
        )
    if name == "sleep-session" and args.minutes > 10080:
        raise BenchError("sleep-session minutes must be1..10080", 2)
    if name in ("release", "timing"):
        steps = [
            *steps,
            "Read prior retained scene; select/acknowledge requested scene, verify readback and timing magic; restore prior scene if selection/verification fails. Requires recovery scene action.",
            "Observe selected-application health for at least 60 seconds; discard only startup before the first two nominal progress intervals, then require at least sixty steady seconds and retain later slowdowns. Preserve diagnostics before restoring a failed selection.",
        ]
    if getattr(args, "seated_desk", False) and name != "sleep-session":
        steps = [
            *steps,
            "After the trial reset/scene9 readback and a passing startup health window: enable the RAM90/0 orientation override; WRITE/require ACK0 for0122,0143,0120,0168,0169,0170,0112 (centered200cm bed). No0113learning. Repeat the health window after these writes. Whole-flash restore returns all original settings.",
        ]
    if getattr(args, "keep_on_margin_failure", False):
        steps = [
            *steps,
            "If only the 25% timing headroom target fails, retain the confirmed application for observation; keep exit 5. Hard budget, fault, acquisition, cap or FPS failures still restore the prior scene.",
        ]
    if getattr(args, "keep_for_diagnostics", False):
        steps = [
            *steps,
            "Retain the confirmed application on margin/detection-cap failure for diagnostics; keep exit5. Restore on hard deadline, faults, acquisition, cache, stale telemetry or FPS failure.",
        ]
    return dict(
        keep_for_diagnostics=getattr(args, "keep_for_diagnostics", False),
        keep_on_margin_failure=getattr(args, "keep_on_margin_failure", False),
        seated_desk=getattr(args, "seated_desk", False),
        application=app,
        device=profile.name,
        host=profile.host,
        serial=profile.serial,
        action=name,
        steps=steps,
        known_good_sha256=profile.known_good_sha256,
        generation=getattr(args, "generation", None),
        previous_generation=profile.previous_generation,
        expected_fps=EXPECTED_FPS.get(app, profile.expected_fps),
        fps_tolerance=frame_tolerance(app, profile.fps_tolerance),
        seconds=getattr(args, "seconds", getattr(args, "duration", None)),
        minutes=getattr(args, "minutes", None),
        deadlines=dict(
            connect=profile.connect_timeout,
            action=profile.action_timeout,
            upload=profile.upload_timeout,
            programmer=profile.programmer_timeout,
            build=profile.build_timeout,
            trial=min(35, profile.trial_timeout),
        ),
        secrets="read only at live API connect; never output or copied",
    )


@contextlib.contextmanager
def device_lease(profile):
    # Coordinate the same physical pair even across different worktrees/profiles.
    root = Path(tempfile.gettempdir()) / "fp2-bench-locks"
    root.mkdir(exist_ok=True, mode=0o700)
    path = root / (profile.fingerprint() + ".lock")
    with open(path, "a", opener=lambda p, f: os.open(p, f, 0o600)) as stream:
        try:
            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise BenchError(
                "another bench process owns this ESP32/programmer pair", 5
            ) from None
        yield


def record_event(stream, decoder, event, epoch):
    """Keep raw events and a named observation for each complete sleep snapshot."""
    from datetime import datetime, timezone

    event["utc"] = datetime.fromtimestamp(epoch + event["t"], timezone.utc).isoformat()
    stream.write(json.dumps(event, allow_nan=False) + "\n")
    previous_gate = decoder.sleep_gates.last
    previous_pair = decoder.sleep_pair
    previous = decoder.sleep_sensor
    previous_path = decoder.sleep_path
    previous_controls = decoder.sleep_controls
    previous_detail = decoder.sleep_details[-1] if decoder.sleep_details else None
    decoder.ingest(event)
    if decoder.sleep_gates.last is not previous_gate:
        stream.write(
            json.dumps(
                dict(
                    kind="sleep_gate",
                    t=event["t"],
                    utc=event["utc"],
                    gate=decoder.sleep_gates.last,
                ),
                allow_nan=False,
            )
            + "\n"
        )
    if decoder.sleep_pair is not previous_pair:
        stream.write(
            json.dumps(
                dict(
                    kind="sleep_pair",
                    t=event["t"],
                    utc=event["utc"],
                    pair=decoder.sleep_pair,
                )
            )
            + "\n"
        )
    sensor = decoder.sleep_sensor
    if sensor is not previous and sensor.get("magic") == 0x534C5035:
        stream.write(
            json.dumps(
                dict(
                    kind="sleep_observation",
                    t=event["t"],
                    utc=event["utc"],
                    sensor=sensor,
                ),
                allow_nan=False,
            )
            + "\n"
        )
    if decoder.sleep_path is not previous_path:
        stream.write(
            json.dumps(
                dict(
                    kind="sleep_path",
                    t=event["t"],
                    utc=event["utc"],
                    path=decoder.sleep_path,
                ),
                allow_nan=False,
            )
            + "\n"
        )
    if decoder.sleep_controls is not previous_controls:
        stream.write(
            json.dumps(
                dict(
                    kind="sleep_control",
                    t=event["t"],
                    utc=event["utc"],
                    controls=decoder.sleep_controls,
                ),
                allow_nan=False,
            )
            + "\n"
        )
    detail = decoder.sleep_details[-1] if decoder.sleep_details else None
    if detail is not previous_detail:
        stream.write(
            json.dumps(
                dict(
                    kind="sleep_detail", t=event["t"], utc=event["utc"], detail=detail
                ),
                allow_nan=False,
            )
            + "\n"
        )
    stream.flush()


async def execute(args, profile, directory, announce):
    from .transports import ESPHome, Flashrom, Process
    from .artifacts import Artifacts
    from .runner import Runner

    decoder = Decoder(
        getattr(args, "app", None)
        if args.bench_action in ("soak", "sleep-session")
        else None
    )
    log = Path(getattr(args, "log", None) or directory / "events.ndjson")
    log.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    with open(log, "x", opener=lambda p, f: os.open(p, f, 0o600)) as stream:
        epoch = time.time() - time.monotonic()

        def sink(event):
            record_event(stream, decoder, event, epoch)

        api = ESPHome(profile, sink)
        process = Process(directory / "commands")
        programmer = Flashrom(profile, process)
        if args.bench_action not in ("status", "soak"):
            # A restored capture replay is local and needs neither adapter.
            offline_collect = (
                args.bench_action == "capture"
                and args.capture_action == "collect"
                and Path(args.session).is_file()
                and json.loads(Path(args.session).read_text()).get("phase")
                == "restored"
            )
            if not offline_collect and not (
                args.bench_action == "capture" and args.capture_action == "adopt"
            ):
                programmer.preflight()
        runner = Runner(
            profile,
            api,
            programmer,
            Artifacts(profile, process),
            announce,
            decoder,
            scratch=directory / "images",
        )
        try:
            name = args.bench_action
            if name == "status":
                result = await runner.status(args.seconds)
            elif name == "sleep-session":
                result = await runner.sleep_session(
                    directory,
                    log,
                    args.minutes,
                    seated_desk=args.seated_desk,
                    generation=args.generation,
                    empty_room_check=args.empty_room_check,
                    vital_history=args.vital_history,
                    paired_vitals=args.paired_vitals,
                    use_installed=args.use_installed,
                    pair_on_trigger=args.pair_on_trigger,
                )
            elif name == "soak":
                announce(
                    f"Subscribe/log for {args.duration:g} seconds; bounded reconnects; "
                    + (
                        "query/verify expected scene; "
                        if args.app
                        else "no radar action; "
                    )
                    + f"Log: {log}"
                )
                result = await runner.soak(args.duration, args.app)
                result["log"] = str(log)
            elif name == "flash":
                result = await runner.flash(args.image, force=args.force)
            elif name == "restore":
                result = await runner.restore()
            elif name == "release":
                result = await runner.release(
                    directory,
                    args.generation,
                    app=args.app,
                    seated_desk=args.seated_desk,
                )
            elif name == "timing":
                result = await runner.timing(
                    directory,
                    args.generation,
                    args.seconds,
                    adc=args.adc,
                    app=args.app,
                    seated_desk=args.seated_desk,
                    keep_on_margin_failure=getattr(
                        args, "keep_on_margin_failure", False
                    ),
                    keep_for_diagnostics=getattr(args, "keep_for_diagnostics", False),
                )
                print_timing(result["timing"], sys.stderr)
                report = result["timing"]
                checks = {
                    "budget": report["budget_passed"],
                    "caps": report["caps_passed"],
                    "faults": not report["faults"],
                    "margin": report.get("margin_passed", True),
                    "cache": report.get("cache_passed", True),
                    "acquisition": report.get("acquisition_passed", True),
                    "frame_rate": report["frame_rate"]["passed"],
                    "telemetry_fresh": report.get("telemetry_fresh", True),
                }
                result["failed_checks"] = [
                    name for name, passed in checks.items() if not passed
                ]
                result["gate_passed"] = not result["failed_checks"]
            elif args.capture_action == "adopt":
                result = await runner.capture_adopt(directory, args.session)
            elif args.capture_action == "start":
                result = await runner.capture_start(
                    directory, args.session, args.seconds
                )
            else:
                result = await runner.capture_collect(
                    args.session, allow_incomplete=args.allow_incomplete
                )
            if api.recording_error:
                result.update(
                    gate_passed=False,
                    failure_exit=2,
                    recording_error="device step completed but observation log persistence failed",
                )
            return result
        finally:
            await api.close()


def main(args):
    result = dict(version=1, command="bench", action=args.bench_action, ok=False)
    code = 0
    try:
        if args.bench_action == "sleep-session":
            if args.pair_on_trigger:
                args.paired_vitals = True
                if args.minutes is None:
                    args.minutes = 30
            if args.minutes is None:
                args.minutes = 1 if args.empty_room_check else 3
        if not args.device:
            raise BenchError(
                "bench requires an explicit --device private profile; no discovery", 2
            )
        profile = Profile.load(args.device)
        result["device"] = profile.name
        proposed = plan(args, profile)
        # Print the complete bounded mutation set before builds, keys or transport access.
        print(json.dumps(dict(plan=proposed), indent=2), file=sys.stderr, flush=True)
        if args.dry_run:
            result.update(
                ok=True,
                dry_run=True,
                plan=proposed,
                install_verified=False,
                note="Offline plan only. Device generation, flashed hash, scene and telemetry are unverified until the live readiness gate passes.",
            )
        elif args.bench_action == "known-good":
            profile.known_good_bytes()
            result.update(
                ok=True,
                size=profile.known_good.stat().st_size,
                sha256=profile.known_good_sha256,
            )
        else:
            directory = Path(
                args.run_dir
                or ROOT
                / ".tools/bench"
                / profile.name
                / (time.strftime("%Y%m%d-%H%M%S") + "-" + uuid.uuid4().hex[:8])
            ).resolve()
            if not directory.is_relative_to(ROOT / ".tools"):
                raise BenchError("--run-dir must be in this worktree .tools/", 2)
            directory.mkdir(parents=True, exist_ok=False, mode=0o700)
            changes = []
            metadata_errors = []

            def announce(text):
                print("STEP: " + text, file=sys.stderr, flush=True)
                changes.append(text)
                try:
                    write_json(
                        directory / "progress.json",
                        dict(version=1, device=profile.name, steps=changes),
                    )
                except OSError as error:
                    metadata_errors.append("progress checkpoint: " + str(error))

            result["run_dir"] = str(directory)
            with device_lease(profile):
                value = asyncio.run(execute(args, profile, directory, announce))
            result.update(ok=value.get("gate_passed", True), result=value)
            if not result["ok"]:
                code = value.get("failure_exit", 5)
            if metadata_errors:
                result.update(ok=False, metadata_errors=metadata_errors)
                code = 2
    except (BenchError, ValueError, OSError, asyncio.TimeoutError) as error:
        code = getattr(
            error, "code", 4 if isinstance(error, asyncio.TimeoutError) else 2
        )
        result.update(
            error=str(error) or "bounded operation timed out",
            error_type=type(error).__name__,
        )
        if hasattr(error, "details"):
            result["details"] = error.details
    except KeyboardInterrupt:
        code = 130
        result.update(
            error="interrupted; inspect the checkpoint/progress; an interrupted write may leave RESET held"
        )
    except Exception as error:
        # Third-party exceptions may carry connection/key parameters. Keep values out of output.
        code = 3
        result.update(
            error="transport/internal failure ("
            + type(error).__name__
            + "); device state may need restore"
        )
    try:
        if "run_dir" in result:
            write_json(Path(result["run_dir"]) / "result.json", result)
        if args.output:
            write_json(args.output, result)
    except OSError as error:
        code = 2
        result.update(ok=False, output_error=str(error))
    print(json.dumps(result, indent=2, allow_nan=False))
    return code
