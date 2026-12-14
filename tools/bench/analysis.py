"""Offline UTC agreement of soak telemetry, camera *labels* and host load.

Only labels-*.ndjson/host-load-*.ndjson are opened in the camera directory.
Images are never needed. Camera zero is provisional: darkness/occlusion can hide
people. The conservative score requires explicit visibility/vacancy or human labels;
raw PIR holds supply motion onsets, never an occupancy duration.
"""

import argparse
from bisect import bisect_right
from collections import Counter
from datetime import datetime, timezone
import hashlib
import json
import math
from os import fstat
from pathlib import Path
import re
import statistics

from .reports import BENCH_LINE, CAPTURE_FIELDS
from . import pir as pir_reference


def timestamp(value):
    if not isinstance(value, str):
        raise ValueError("UTC timestamps must be strings")
    value = datetime.fromisoformat(value.replace("Z", "+00:00"))
    if value.tzinfo is None:
        raise ValueError("UTC timestamps must include an offset")
    return value.timestamp()


def utc(value):
    return datetime.fromtimestamp(value, timezone.utc).isoformat(
        timespec="milliseconds"
    )


def interval(value):
    first, last = value.split("/", 1)
    first, last = timestamp(first), timestamp(last)
    if first >= last:
        raise ValueError("interval must have positive duration")
    return first, last


def snapshot(path):
    """Read a bounded snapshot without locking/following a growing log."""
    path = Path(path)
    if (
        path.suffix.lower() not in (".log", ".ndjson", ".json")
        or path.resolve().suffix.lower() not in (".log", ".ndjson", ".json")
        or "frames" in path.parts
        or "frames" in path.resolve().parts
    ):
        raise ValueError("only text telemetry inputs are allowed; never camera frames")
    with path.open("rb") as stream:
        data = stream.read(fstat(stream.fileno()).st_size)
    complete, _, tail = data.rpartition(b"\n")
    rows = []
    for number, line in enumerate(complete.splitlines(), 1):
        if line.strip():
            try:
                rows.append(json.loads(line))
            except (ValueError, UnicodeDecodeError) as error:
                raise ValueError(
                    f"{path.name}:{number}: invalid complete JSON row"
                ) from error
    return rows, dict(
        file=path.name,
        bytes=len(data),
        sha256=hashlib.sha256(data).hexdigest(),
        ignored_tail_bytes=len(tail),
    )


class Series:
    def __init__(self, rows=()):
        self.rows = sorted(rows, key=lambda row: row[0])
        self.times = [row[0] for row in self.rows]

    def at(self, at, max_age=None):
        i = bisect_right(self.times, at) - 1
        if i < 0 or (max_age is not None and at - self.times[i] > max_age):
            return None
        return self.rows[i][1]


def read_radar(path):
    rows, source = snapshot(path)
    states, heartbeat, counters, transport = {}, [], {}, {}
    stamps = []
    for row in rows:
        if "utc" not in row:
            continue
        at = timestamp(row["utc"])
        stamps.append(at)
        heartbeat.append((at, True))
        if row.get("kind") == "state":
            name, value = row.get("object_id"), row.get("value")
            if name in ("room_presence", "radar_target_count") or re.fullmatch(
                r"native_zone_\d+_occupancy", name or ""
            ):
                if (
                    name == "room_presence"
                    and value is not None
                    and type(value) is not bool
                ):
                    raise ValueError("room presence must be boolean or null")
                states.setdefault(name, []).append((at, value))
        match = BENCH_LINE.search(row.get("message", ""))
        if match:
            slot, value = (int(s, 16) for s in match.groups())
            # Capture ABI extension: raw f22d/f22e/f22f reports. These fields
            # are absent in old captures; never infer a zero gap for them.
            if slot in (0x2D, 0x2E, 0x2F):
                transport.setdefault(slot, []).append((at, value))
            if 0x10 <= slot < 0x10 + len(CAPTURE_FIELDS):
                counters.setdefault(CAPTURE_FIELDS[slot - 0x10], []).append((at, value))
    if not stamps:
        raise ValueError("radar log has no UTC telemetry")
    return dict(
        zones={k: Series(v) for k, v in states.items() if k.startswith("native_zone_")},
        presence=Series(states.get("room_presence", [])),
        count=Series(states.get("radar_target_count", [])),
        heartbeat=Series(heartbeat),
        counters={k: Series(v) for k, v in counters.items()},
        transport=transport,
        start=min(stamps),
        end=max(stamps),
    ), source


def camera_inputs(directory):
    directory = Path(directory)
    if "frames" in directory.parts or "frames" in directory.resolve().parts:
        raise ValueError("camera frames directory is forbidden")
    # Deliberately nonrecursive, exact metadata name patterns. Never inspect frame paths.
    return sorted(directory.glob("labels-????-??-??.ndjson")), sorted(
        directory.glob("host-load-????-??-??.ndjson")
    )


def read_camera(paths):
    labels, sources = [], []
    for path in paths:
        rows, source = snapshot(path)
        sources.append(source)
        for row in rows:
            # A failed camera fetch is an explicit unknown, breaking any prior hold.
            count = None if "error" in row else row.get("n")
            if "error" not in row and (type(count) is not int or count < 0):
                raise ValueError("camera n must be a nonnegative integer")
            labels.append((timestamp(row["utc"]), count))
    if not labels:
        raise ValueError("no camera labels")
    return Series(labels), sources


def read_load(paths):
    samples, sources = [], []
    for path in paths:
        rows, source = snapshot(path)
        sources.append(source)
        for row in rows:
            loads = re.findall(r"[-+]?\d+(?:\.\d+)?", str(row.get("load", "")))
            cpu = re.findall(r"\d+(?:\.\d+)?", str(row.get("cpu_user_sys_idle", "")))
            if not loads or len(cpu) != 3:
                raise ValueError(
                    "host load row requires load average and user/sys/idle percentages"
                )
            busy = 100 - float(cpu[2])
            if not 0 <= busy <= 100:
                raise ValueError("invalid CPU idle percentage")
            samples.append(
                (timestamp(row["utc"]), dict(load1=float(loads[0]), busy=busy))
            )
    return Series(samples), sources


def contains(ranges, at):
    return any(a <= at < b for a, b in ranges)


def score(truth, radar):
    if truth is None or radar is None:
        return "unknown"
    return ("true_" if truth == radar else "false_") + (
        "positive" if radar else "negative"
    )


def spans(rows, key):
    """Merge adjacent UTC-second cells, retaining their exact denominator."""
    result = []
    for row in rows:
        value = row[key]
        if (
            result
            and result[-1]["value"] == value
            and result[-1]["end_epoch"] == row["second"]
        ):
            result[-1]["end_epoch"] += 1
        else:
            result.append(
                dict(
                    start_epoch=row["second"], end_epoch=row["second"] + 1, value=value
                )
            )
    return [
        dict(
            start=utc(r["start_epoch"]),
            end=utc(r["end_epoch"]),
            seconds=r["end_epoch"] - r["start_epoch"],
            value=r["value"],
        )
        for r in result
    ]


def camera_episodes(camera, start, end, bridge=3):
    episodes = []
    for at, count in camera.rows:
        if not start <= at < end or count is None or count == 0:
            continue
        if not episodes or at - episodes[-1][1] > bridge:
            episodes.append([at, at])
        else:
            episodes[-1][1] = at
    return episodes


def latencies(camera, radar, start, end, bridge=3):
    result = []
    observed_rises = [
        r["start"] for r in pir_reference.episodes(radar.rows) if not r["left_censored"]
    ]
    episodes = camera_episodes(camera, start, end, bridge)
    for index, (first, last) in enumerate(episodes):
        until = episodes[index + 1][0] if index + 1 < len(episodes) else end
        on_at = next((t for t in observed_rises if first <= t <= last + 1.5), None)
        off_at = next(
            (t for t, value in radar.rows if last <= t < until and value is False), None
        )
        initial = radar.at(first)
        prior = [t for t in observed_rises if first - 10 <= t <= first]
        if initial is True:
            on_at = max(prior) if prior else None
        final = radar.at(last)
        result.append(
            dict(
                camera_first=utc(first),
                camera_last=utc(last),
                entry_status="radar_precedes_camera"
                if initial is True and prior
                else "already_on_left_censored"
                if initial is True
                else "detected"
                if on_at is not None
                else "not_seen_during_camera_episode",
                entry_seconds=(on_at - first) if on_at is not None else None,
                exit_status="unknown_radar"
                if final is None
                else "radar_already_off"
                if final is False
                else "cleared_after_last_visible"
                if off_at is not None
                else "right_censored",
                exit_seconds=(off_at - last)
                if final is True and off_at is not None
                else None,
                radar_clear=utc(off_at) if off_at is not None else None,
                scope="camera visibility episode; a zero gap/darkness does not establish a physical exit",
            )
        )
    return result


def load_activity(rows, load, lag, high_busy):
    cohorts = {
        scope: {level: [] for level in ("high", "low")}
        for scope in ("all", "conservative_empty", "camera_zero")
    }
    for row in rows:
        sample = load.at(row["second"] - lag, 30)
        if sample is None or row["radar"] is None:
            continue
        level = "high" if sample["busy"] >= high_busy else "low"
        scopes = (
            ["all"]
            + (["conservative_empty"] if row["truth"] is False else [])
            + (["camera_zero"] if row["camera"] is False else [])
        )
        for scope in scopes:
            cohorts[scope][level].append((row, sample))
    result = {}
    for scope, levels in cohorts.items():
        result[scope] = {}
        for level, samples in levels.items():
            result[scope][level] = dict(
                seconds=len(samples),
                presence_seconds=sum(r["radar"] for r, _ in samples),
                observed_births=sum(r["births"] or 0 for r, _ in samples),
                presence_fraction=statistics.fmean(r["radar"] for r, _ in samples)
                if samples
                else None,
                count_positive_fraction=statistics.fmean(
                    r["count"] > 0 for r, _ in samples if r["count"] is not None
                )
                if any(r["count"] is not None for r, _ in samples)
                else None,
                mean_load1=statistics.fmean(s["load1"] for _, s in samples)
                if samples
                else None,
                mean_cpu_busy=statistics.fmean(s["busy"] for _, s in samples)
                if samples
                else None,
            )
    return dict(
        lag_seconds=lag,
        cpu_busy_high_threshold=high_busy,
        cohorts=result,
        scope="descriptive, serially correlated samples; no fan tachometer or causal attribution",
    )


def score_counts(rows, key, *, explained=False):
    counts = Counter(r[key] for r in rows)
    names = (
        "true_positive",
        "false_positive",
        "true_negative",
        "false_negative",
        "unknown",
    )
    if explained:
        names += ("explained_positive",)
    return {name: counts[name] for name in names}


def read_document(path):
    path = Path(path)
    if (
        path.suffix != ".json"
        or path.resolve().suffix != ".json"
        or "frames" in path.parts
        or "frames" in path.resolve().parts
    ):
        raise ValueError("reference input must be a text JSON interval document")
    with path.open("rb") as stream:
        data = stream.read(fstat(stream.fileno()).st_size)
    return json.loads(data), dict(
        path=str(path),
        file=path.name,
        bytes=len(data),
        sha256=hashlib.sha256(data).hexdigest(),
    )


def motion_sources(document):
    if document is None:
        return []
    if (
        not isinstance(document, dict)
        or set(document) != {"version", "intervals"}
        or type(document["version"]) is not int
        or document["version"] != 1
        or not isinstance(document["intervals"], list)
    ):
        raise ValueError("motion sources need version 1 and an intervals list")
    result = []
    for row in document["intervals"]:
        if (
            not isinstance(row, dict)
            or set(row) != {"name", "start", "end"}
            or not isinstance(row["name"], str)
            or not row["name"].strip()
        ):
            raise ValueError(
                "each motion interval needs a nonempty name, start and end"
            )
        first, last = timestamp(row["start"]), timestamp(row["end"])
        if first >= last:
            raise ValueError("motion interval must have positive duration")
        result.append((first, last, row["name"]))
    return sorted(result)


def read_steps(path):
    if path is None:
        return [], None
    rows, source = snapshot(path)
    steps = []
    for row in rows:
        if row.get("phase") not in ("rest", "load"):
            raise ValueError("load step phase must be rest or load")
        steps.append((timestamp(row["utc"]), row["phase"]))
    steps.sort()
    if not steps or len({at for at, _ in steps}) != len(steps):
        raise ValueError("load steps need unique UTC timestamps")
    return steps, source


def step_activity(rows, steps, finish):
    def summary(selected):
        observed = [r for r in selected if r["radar"] is not None]
        births = [
            r["births"]
            for r in selected
            if r["births"] is not None and r["birth_update"]
        ]
        return dict(
            seconds=len(selected),
            radar_observed_seconds=len(observed),
            presence_seconds=sum(r["radar"] for r in observed),
            presence_fraction=statistics.fmean(r["radar"] for r in observed)
            if observed
            else None,
            observed_births=sum(births),
            birth_counter_observed_seconds=len(births),
        )

    phases = {name: [] for name in ("rest", "load")}
    per_step = []
    for i, (first, phase) in enumerate(steps):
        last = min(finish, steps[i + 1][0] if i + 1 < len(steps) else finish)
        selected = [r for r in rows if first <= r["second"] < last]
        if not selected:
            continue
        phases[phase].extend(selected)
        per_step.append(
            dict(start=utc(first), end=utc(last), phase=phase, **summary(selected))
        )
    return dict(
        steps=per_step,
        by_phase={name: summary(selected) for name, selected in phases.items()},
        scope="scheduled phases, no causal attribution; births are sampled cumulative-counter deltas and may lag a boundary; missing counters are unknown",
    )


def analyze(
    radar_path,
    camera_dir,
    *,
    start=None,
    end=None,
    visible=(),
    empty=(),
    pir=(),
    camera_age=2.5,
    high_busy=50,
    bridge=3,
    pir_document=None,
    motion_document=None,
    load_steps=(),
):
    scheduled = motion_sources(motion_document)
    radar, source = read_radar(radar_path)
    cameras, loads = camera_inputs(camera_dir)
    camera, camera_sources = read_camera(cameras)
    load, load_sources = read_load(loads)
    begin = max(
        radar["start"], camera.times[0], timestamp(start) if start else -math.inf
    )
    finish = min(
        radar["end"], camera.times[-1] + 1, timestamp(end) if end else math.inf
    )
    if finish <= begin:
        raise ValueError(
            f"no overlapping UTC window: radar {utc(radar['start'])}..{utc(radar['end'])}, camera {utc(camera.times[0])}..{utc(camera.times[-1])}"
        )
    reference = (
        pir_reference.parse(pir_document, timestamp)
        if pir_document is not None
        else dict(
            schema="explicit_presence_labels", presence=list(pir), sensors=[], onsets=[]
        )
    )
    pir = reference["presence"]
    motion_matches, corroborated = pir_reference.associate(
        reference, radar["presence"].rows, begin, finish
    )
    births = radar["counters"].get("track_births", Series())
    birth_updates = {math.ceil(at) for at in births.times}
    rows = []
    for second in range(math.ceil(begin), math.floor(finish)):
        n = camera.at(second, camera_age)
        cam = None if n is None else n > 0
        present = (
            radar["presence"].at(second) if radar["heartbeat"].at(second, 10) else None
        )
        truth, reason = (
            None,
            "unverified_camera_zero" if cam is False else "missing_camera",
        )
        if cam is True:
            truth, reason = True, "camera_positive"
        elif any(a <= second < b and value is True for a, b, value in pir):
            truth, reason = True, "explicit_reference_positive"
        elif n is not None and contains(visible, second):
            truth, reason = False, "explicit_visible_camera_zero"
        elif contains(corroborated, second):
            truth, reason = None, "motion_corroborated_radar_episode_duration_unknown"
        elif contains(empty, second):
            truth, reason = False, "owner_labelled_empty"
        else:
            for first, last, value in pir:
                if first <= second < last:
                    truth, reason = value, "explicit_reference_interval"
                    break
        before, after = births.at(second - 1), births.at(second)
        birth_delta = (
            after - before
            if before is not None and after is not None and after >= before
            else None
        )
        names = tuple(
            sorted({name for first, last, name in scheduled if first <= second < last})
        )
        reference_score = score(truth, present)
        adjusted = (
            "explained_positive"
            if names and reference_score == "false_positive"
            else reference_score
        )
        literal_reference = score(cam, present)
        literal_adjusted = (
            "explained_positive"
            if names and literal_reference == "false_positive"
            else literal_reference
        )
        rows.append(
            dict(
                second=second,
                radar=present,
                camera=cam,
                truth=truth,
                truth_source=reason,
                camera_reference_score=literal_reference,
                motion_sources=names,
                reference_score=reference_score,
                births=birth_delta,
                birth_update=second in birth_updates,
                count=radar["count"].at(second),
                camera_score=literal_adjusted,
                score=adjusted,
            )
        )
    if not rows:
        raise ValueError("overlap has no complete UTC-second samples")
    edges = []
    previous = object()
    for at, value in radar["presence"].rows:
        if value != previous:
            if begin <= at < finish:
                edges.append(dict(utc=utc(at), presence=value))
            previous = value
    zone_edges = []
    for name, series in radar["zones"].items():
        previous = object()
        for at, value in series.rows:
            if value != previous and begin <= at < finish:
                zone_edges.append(
                    dict(utc=utc(at), zone=int(name.split("_")[2]), occupied=value)
                )
            previous = value
    zone_edges.sort(key=lambda row: row["utc"])
    counter_activity = {}
    for name in ("track_births", "presence_rises", "zone_changes", "boots"):
        values = radar["counters"].get(name, Series()).rows
        values = [(t, v) for t, v in values if begin <= t < finish]
        delta = sum(b - a for (_, a), (_, b) in zip(values, values[1:]) if b >= a)
        counter_activity[name] = dict(
            observations=len(values),
            observed_delta=delta,
            scope="counter increments, not point coordinates or causal fan evidence",
        )
    intervals = spans(rows, "score")
    literal = spans(rows, "camera_score")
    return dict(
        version=1,
        window=dict(start=utc(begin), end=utc(finish), scored_seconds=len(rows)),
        sources=[source, *camera_sources, *load_sources],
        coverage=dict(
            radar_start=utc(radar["start"]),
            radar_end=utc(radar["end"]),
            camera_start=utc(camera.times[0]),
            camera_end=utc(camera.times[-1]),
            camera_unknown_samples=sum(n is None for _, n in camera.rows),
            load_start=utc(load.times[0]) if load.times else None,
            load_end=utc(load.times[-1]) if load.times else None,
        ),
        policy=dict(
            camera_max_age_seconds=camera_age,
            radar_max_heartbeat_gap_seconds=10,
            camera_episode_bridge_seconds=bridge,
            visible=[list(x) for x in visible],
            owner_empty=[list(x) for x in empty],
            pir=[list(x) for x in pir],
            pir_schema=reference["schema"],
            pir_match_tolerance_seconds=10,
            camera_zero="unknown unless explicitly visible/empty/reference-labelled; positive camera wins",
        ),
        agreement=score_counts(rows, "score", explained=motion_document is not None),
        reference_agreement=score_counts(rows, "reference_score"),
        scheduled_motion=dict(
            intervals=[
                dict(start=utc(a), end=utc(b), name=name) for a, b, name in scheduled
            ],
            source_overlap_intervals=[
                r for r in spans(rows, "motion_sources") if r["value"]
            ],
            explained_positive_intervals=[
                r for r in intervals if r["value"] == "explained_positive"
            ],
            scope="known scheduled source overlap explains a nuisance candidate, not proof of cause; camera/reference positives and unknowns are never converted to success",
        ),
        load_steps=step_activity(rows, load_steps, finish),
        literal_camera_agreement=score_counts(
            rows, "camera_score", explained=motion_document is not None
        ),
        reference_literal_camera_agreement=score_counts(rows, "camera_reference_score"),
        disagreements=[r for r in intervals if r["value"].startswith("false_")],
        literal_camera_disagreements=[
            r for r in literal if r["value"].startswith("false_")
        ],
        unknown_intervals=[r for r in intervals if r["value"] == "unknown"],
        pir_reference=reference,
        pir_motion_matches=motion_matches,
        corroborated_radar_intervals=[
            dict(start=utc(a), end=utc(b)) for a, b in corroborated
        ],
        camera_visibility_latencies=latencies(
            camera, radar["presence"], begin, finish, bridge
        ),
        radar_presence_edges=edges,
        radar_zone_edges=zone_edges,
        counter_activity=counter_activity,
        capture_counters_at_end={
            name: series.at(finish) for name, series in radar["counters"].items()
        },
        acquisition_reports={
            "max_delivery_gap_ms": max(
                (v for t, v in radar["transport"].get(0x2D, []) if begin <= t < finish),
                default=None,
            ),
            "max_serviced_start_gap_ms": max(
                (v for t, v in radar["transport"].get(0x2E, []) if begin <= t < finish),
                default=None,
            ),
            "raw_mode_values": sorted(
                {v for t, v in radar["transport"].get(0x2F, []) if begin <= t < finish}
            ),
            "scope": "reported cumulative per-boot maxima observed in this window; missing is unknown",
        },
        radar_vs_host_load=[
            load_activity(rows, load, lag, high_busy) for lag in (0, 60, 300)
        ],
        limitations=[
            "Camera-positive labels establish a visible human, not a surveyed trajectory.",
            "Camera zero may be darkness/occlusion; literal scores are not certified false positives.",
            "PIR on/off intervals are held motion outputs, not human occupancy or physical exit times.",
            "PIR/radar onset matching is retrospective within +/-10s; matched duration stays unknown, not filled as true occupancy.",
            "Inactive PIRs cannot rule out a seated person; explicit reference negatives retain that limitation.",
            "State is sampled at integer UTC seconds by past-only hold; latency uses original event timestamps.",
            "Host load is a fan proxy, not measured RPM; occupancy/thermal inertia confound correlation.",
        ],
    )


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--radar", required=True)
    p.add_argument("--camera-dir", required=True)
    p.add_argument("--start")
    p.add_argument("--end")
    p.add_argument("--output", required=True)
    p.add_argument(
        "--visible", action="append", type=interval, default=[], metavar="START/END"
    )
    p.add_argument(
        "--empty", action="append", type=interval, default=[], metavar="START/END"
    )
    p.add_argument(
        "--pir",
        help="per-sensor PIR interval JSON; raw holds are motion indications, not occupancy",
    )
    p.add_argument(
        "--motion-sources",
        help="JSON version 1 named scheduled-motion intervals; overlap is explanation, not causal proof",
    )
    p.add_argument(
        "--load-steps",
        help="NDJSON utc/phase rest|load; report presence and observed births per step",
    )
    p.add_argument("--camera-max-age", type=float, default=2.5)
    p.add_argument("--high-busy", type=float, default=50)
    a = p.parse_args(argv)
    if (
        not math.isfinite(a.camera_max_age)
        or a.camera_max_age <= 0
        or not 0 <= a.high_busy <= 100
    ):
        p.error("invalid camera age/CPU threshold")
    pir_document = motion_document = None
    reference_sources = []
    if a.pir:
        pir_document, source = read_document(a.pir)
        reference_sources.append(source)
    if a.motion_sources:
        motion_document, source = read_document(a.motion_sources)
        reference_sources.append(source)
    steps, source = read_steps(a.load_steps)
    if source:
        reference_sources.append(source)
    result = analyze(
        a.radar,
        a.camera_dir,
        start=a.start,
        end=a.end,
        visible=a.visible,
        empty=a.empty,
        pir_document=pir_document,
        camera_age=a.camera_max_age,
        high_busy=a.high_busy,
        motion_document=motion_document,
        load_steps=steps,
    )
    result["sources"].extend(reference_sources)
    destination = Path(a.output)
    if destination.suffix.lower() != ".json":
        p.error("analysis output must be JSON, never an image")
    resolved = destination.resolve()
    if (
        "frames" in destination.parts
        or "frames" in resolved.parts
        or (
            Path(a.camera_dir).resolve() in resolved.parents
            or resolved == Path(a.camera_dir).resolve()
        )
        or resolved == Path(a.radar).resolve()
        or any(
            value and resolved == Path(value).resolve()
            for value in (a.pir, a.motion_sources, a.load_steps)
        )
    ):
        p.error(
            "output must be separate from the read-only camera/log/reference inputs"
        )
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(
        json.dumps(
            {
                key: result[key]
                for key in (
                    "window",
                    "agreement",
                    "literal_camera_agreement",
                    "acquisition_reports",
                    "camera_visibility_latencies",
                    "pir_motion_matches",
                )
            },
            indent=2,
        )
    )
    print(
        f"Disagreement intervals: {len(result['disagreements'])} conservative / {len(result['literal_camera_disagreements'])} literal; details: {a.output}"
    )


if __name__ == "__main__":
    main()
