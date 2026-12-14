"""python -m sim suite|validate|replay|compare"""

import argparse
import json
from pathlib import Path
import time
import numpy as np
from .native import Native
from .model import Simulator, Effects, Waveform
from .scenarios import SCENARIOS
from .metrics import Scorer
from .recording import Recording


def save(path, result):
    Path(path).write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest="command", required=True)
    suite = sub.add_parser("suite")
    suite.add_argument("--output", default=".tools/results.json")
    suite.add_argument(
        "--capon-kernel",
        choices=("exact", "lags"),
        help="override the firmware build default",
    )
    suite.add_argument("--snr-db", type=float, default=0.0)
    suite.add_argument(
        "--idle-recording",
        help="fit measured room noise/coherent clutter from a v2 snapshot",
    )
    suite.add_argument(
        "--calibration-recording",
        help="use device phase calibration with the default synthetic room",
    )
    suite.add_argument("--sensitivity", type=int, choices=(1, 2, 3, 4), default=2)
    suite.add_argument("--seed", type=int, default=6843)
    suite.add_argument("--scenario", choices=[s.name for s in SCENARIOS])
    suite.add_argument(
        "--max-frames",
        type=int,
        help="smoke only; truncation recorded, never a full baseline",
    )
    val = sub.add_parser("validate")
    val.add_argument("--output", default=".tools/validation.json")
    rep = sub.add_parser("replay")
    rep.add_argument("recording")
    rep.add_argument("--output", default=".tools/replay.json")
    rep.add_argument("--dss-prefix")
    comp = sub.add_parser("compare")
    comp.add_argument("before")
    comp.add_argument("after")
    comp.add_argument(
        "--gate", help="JSON scenario -> metric -> {min,max}; explicit absolute gates"
    )
    args = p.parse_args()
    if args.command == "compare":
        before, after = [
            json.loads(Path(x).read_text()) for x in (args.before, args.after)
        ]
        if any(
            before.get(k) != after.get(k)
            for k in ("sensitivity", "calibration_hex", "idle_profile")
        ):
            raise SystemExit("incomparable measurement/calibration settings")
        if (
            before["seed"] != after["seed"]
            or before["effects"] != after["effects"]
            or before["waveform"] != after["waveform"]
        ):
            raise SystemExit("incomparable scene settings")
        if before["truncated"] or after["truncated"]:
            raise SystemExit("truncated runs are not regression baselines")
        if set(before["scores"]) != set(after["scores"]):
            raise SystemExit("incomparable scenario sets")
        gates = json.loads(Path(args.gate).read_text()) if args.gate else {}
        failures = []
        for scenario, metrics in after["scores"].items():
            if (
                scenario not in before["scores"]
                or metrics["frames"] != before["scores"][scenario]["frames"]
            ):
                raise SystemExit("incomparable scenarios/frame counts")
            for key, value in metrics.items():
                old = before["scores"][scenario][key]
                if value is not None and old is not None:
                    print(f"{scenario:20} {key:26} {value - old:+.5g}")
            for key, limits in gates.get(scenario, {}).items():
                value = metrics[key]
                if (
                    value is None
                    or value < limits.get("min", -np.inf)
                    or value > limits.get("max", np.inf)
                ):
                    failures.append(f"{scenario}.{key}={value}")
        if set(gates) - set(after["scores"]):
            failures.append("gate names absent scenario")
        if failures:
            raise SystemExit("gate failed: " + ", ".join(failures))
        return
    kernel = getattr(args, "capon_kernel", None)
    native = Native(capon_lags=None if kernel is None else kernel == "lags")
    try:
        if args.command == "validate":
            from .validation import validate

            result = validate(native)
            save(args.output, result)
            print(json.dumps(result, indent=2))
            if not result["passed"]:
                raise SystemExit(1)
        elif args.command == "replay":
            rec = Recording(args.recording)
            if rec.meta["version"] == 2:
                from tools.bench.radar_capture_extract import check_recording
                from .recording import capture_native_options

                native.close()
                native = Native(
                    rec.record, **capture_native_options(rec.meta["capture"])
                )
                try:
                    result = check_recording(args.recording, native)
                except ValueError:
                    image = Path(args.recording) / "dss.rprc"
                    if not image.exists():
                        raise
                    from .ti_capture import replay as replay_ti
                    from tools.build.build import prefix

                    result = replay_ti(
                        args.recording,
                        image.read_bytes(),
                        args.dss_prefix or prefix("c6x"),
                    )
                if (Path(args.recording) / "mss-flight.bin").exists():
                    from .flight import replay as replay_mss

                    result["mss"] = replay_mss(
                        (Path(args.recording) / "mss-flight.bin").read_bytes(),
                        (Path(args.recording) / "mss.rprc").read_bytes(),
                    )
                result.update(
                    firmware=native.fingerprint,
                    provenance=rec.meta["provenance"],
                    scope="DSS pre-frame snapshot; MSS identity included when its flight recorder is present",
                )
                save(args.output, result)
                print(json.dumps(result, indent=2))
                return
            native.reset(rec.record)
            frames = []
            scorer = Scorer() if rec.truth is not None else None
            for index, (number, data) in enumerate(zip(rec.numbers, rec.frames)):
                cube = native.range(data) if rec.kind == "adc" else data
                points, tracks, zones = native.frame(cube, number)
                frames.append(
                    dict(
                        number=number,
                        points=points.tolist(),
                        tracks=tracks.tolist(),
                        zones=zones,
                    )
                )
                if scorer is not None:
                    scorer.add(
                        index * Waveform.firmware().frame_s,
                        rec.truth[index],
                        points,
                        tracks,
                        zones,
                    )
            save(
                args.output,
                dict(
                    firmware=native.fingerprint,
                    provenance=rec.meta["provenance"],
                    frames=frames,
                    scores=scorer.result() if scorer is not None else None,
                ),
            )
            print(
                f"Replayed {len(frames)} frames; "
                + (
                    "scored against supplied truth"
                    if scorer is not None
                    else "no truth: quality metrics unavailable"
                )
            )
        else:
            effects = Effects(snr_db=args.snr_db)
            profile = None
            record_path = args.idle_recording or args.calibration_recording
            calibration = Recording(record_path).record if record_path else None
            if args.idle_recording:
                from .real import IdleProfile, CalibratedSimulator

                native.reset(calibration)
                profile = IdleProfile(args.idle_recording, native)
            scenarios = SCENARIOS
            result = dict(
                version=1,
                seed=args.seed,
                waveform=Waveform.firmware().metadata(),
                firmware=native.fingerprint,
                effects=vars(effects),
                sensitivity=args.sensitivity,
                calibration_hex=calibration.hex() if calibration else None,
                idle_profile=profile.metadata() if profile else None,
                truncated=args.max_frames is not None,
                scores={},
            )
            print(
                "scenario              frames    Pd     false/f  countMAE continuity zones  seconds",
                flush=True,
            )
            for scenario in scenarios:
                if args.scenario and scenario.name != args.scenario:
                    continue
                native.reset(calibration)
                sim = (
                    CalibratedSimulator(native, profile, args.seed, effects)
                    if profile
                    else Simulator(native, args.seed, effects)
                )
                score = Scorer()
                count = round(scenario.duration / sim.w.frame_s)
                if args.max_frames:
                    count = min(count, args.max_frames)
                start = time.monotonic()
                for i in range(count):
                    t = i * sim.w.frame_s
                    scatterers, truth = scenario.scene(t, background=profile is None)
                    walls = ((0, -3.0), (2, -1.0))
                    cube = (
                        sim.cube(scatterers, t, walls)
                        if profile
                        else native.range(sim.adc(scatterers, t, walls))
                    )
                    points, tracks, zones = native.frame(cube, i, mode=args.sensitivity)
                    room_truth, scoring = truth, {}
                    score.add(t, room_truth, points, tracks, zones, **scoring)
                    if i and i % 1000 == 0:
                        print(f"  {scenario.name}: {i}/{count}", flush=True)
                metrics = score.result()
                result["scores"][scenario.name] = metrics
                elapsed = time.monotonic() - start
                result.setdefault("runtime_s", {})[scenario.name] = elapsed

                def fmt(v):
                    return "n/a" if v is None else f"{v:.3f}"

                print(
                    f"{scenario.name:22} {count:5} {fmt(metrics['detection_probability']):>6} "
                    f"{metrics['false_points_per_frame']:8.2f} {metrics['people_count_mae']:8.3f} "
                    f"{fmt(metrics['track_continuity']):>10} {metrics['zone_accuracy']:5.3f} {elapsed:7.1f}",
                    flush=True,
                )
                save(args.output, result)
    finally:
        native.close()


if __name__ == "__main__":
    main()
