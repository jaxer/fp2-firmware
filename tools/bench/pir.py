"""Pure parsing and event association for PIR motion indications.

A held output is not human occupancy. Only uncensored rising edges participate
in latency/corroboration; falling edges never define a person's exit.
"""

import math


def parse(document, parse_time):
    if isinstance(document, list):
        presence = []
        for row in document:
            if type(row.get("present")) is not bool:
                raise ValueError(
                    "PIR label list requires explicit human-label present booleans"
                )
            a, b = parse_time(row["start"]), parse_time(row["end"])
            if a >= b:
                raise ValueError("reference interval must have positive duration")
            presence.append((a, b, row["present"]))
        return dict(
            schema="explicit_presence_labels", presence=presence, sensors=[], onsets=[]
        )
    if not isinstance(document, dict) or document.get("version") != 1:
        raise ValueError("PIR document requires version 1 and sensors")
    sensors = document.get("sensors")
    if isinstance(sensors, dict):
        sensors = [dict(value, id=key) for key, value in sensors.items()]
    if not isinstance(sensors, list):
        raise ValueError("PIR sensors must be a list or id-keyed object")
    normalized, onsets, seen = [], [], set()
    for sensor in sensors:
        name = sensor.get("id")
        if not isinstance(name, str) or not name or name in seen:
            raise ValueError("PIR sensor ids must be nonempty and unique")
        seen.add(name)
        hold = sensor.get("hold_seconds")
        if hold is not None and (
            isinstance(hold, bool)
            or not isinstance(hold, (int, float))
            or not math.isfinite(hold)
            or hold <= 0
        ):
            raise ValueError("PIR hold_seconds must be positive or omitted")
        intervals = []
        for row in sensor["intervals"]:
            start = parse_time(row["start"])
            end = parse_time(row["end"]) if row.get("end") is not None else None
            if end is not None and start >= end:
                raise ValueError("PIR interval end must follow start")
            censored = row.get("left_censored", False)
            if type(censored) is not bool:
                raise ValueError("left_censored must be boolean")
            item = dict(start=start, end=end, left_censored=censored)
            if item not in intervals:
                intervals.append(item)
        intervals.sort(key=lambda row: row["start"])
        for a, b in zip(intervals, intervals[1:]):
            if a["end"] is not None and a["end"] > b["start"]:
                raise ValueError(f"overlapping PIR intervals for {name}")
        for row in intervals:
            if not row["left_censored"]:
                onsets.append(dict(sensor=name, at=row["start"], hold_seconds=hold))
        normalized.append(dict(id=name, hold_seconds=hold, intervals=intervals))
    return dict(
        schema="per_sensor_motion",
        presence=[],
        sensors=normalized,
        onsets=sorted(onsets, key=lambda row: row["at"]),
    )


def episodes(rows):
    """Observed radar on/off transitions, keeping initial/unknown state censored."""
    result, current, previous = [], None, None
    for at, value in rows:
        if value == previous:
            continue
        if current is not None:
            current["end"] = at
            current["end_censored"] = value is None
            result.append(current)
            current = None
        if value is True:
            current = dict(
                start=at, end=None, left_censored=previous is None, end_censored=True
            )
        previous = value
    if current is not None:
        result.append(current)
    return result


def associate(reference, radar_rows, start, end, tolerance=10):
    """Retrospective temporal matches, not a claim that two sensors share a FOV."""
    observed = [r for r in episodes(radar_rows) if not r["left_censored"]]
    matches = []
    corroborated = []
    for onset in reference["onsets"]:
        if not start <= onset["at"] < end:
            continue
        candidates = [r for r in observed if abs(r["start"] - onset["at"]) <= tolerance]
        candidates.sort(key=lambda r: (abs(r["start"] - onset["at"]), r["start"]))
        chosen = candidates[0] if candidates else None
        match = dict(
            **onset,
            radar_start=chosen["start"] if chosen else None,
            radar_minus_pir_seconds=chosen["start"] - onset["at"] if chosen else None,
            status="ambiguous"
            if len(candidates) > 1
            else "matched"
            if chosen
            else "no_nearby_radar_rise",
            candidate_rises=[r["start"] for r in candidates],
        )
        matches.append(match)
        if chosen is not None:
            pair = (
                chosen["start"],
                chosen["end"] if chosen["end"] is not None else end,
            )
            if pair not in corroborated:
                corroborated.append(pair)
    return matches, corroborated
