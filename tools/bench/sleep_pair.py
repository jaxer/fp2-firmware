"""Decode the sleep timing build's two independent report clocks."""

import struct


def decode(payload, stamp):
    frame, flags, center, depth = struct.unpack_from("<IBBH", payload, 9)
    x, y = struct.unpack_from("<hh", payload, 41)

    def arm(offset, mask):
        raw = payload[offset : offset + 12]
        return dict(
            emitted=bool(flags & mask),
            record_hex=raw.hex(),
            stage=raw[11],
            range_bin=raw[0],
            heart=raw[3],
            heart_confidence=raw[5],
            breath=raw[6],
            breath_confidence=raw[8],
        )

    arm_name = "cardiac" if payload[5:9] == b"SVP2" else "uniform"
    return dict(
        t=stamp,
        frame=frame,
        locked=bool(flags & 4),
        present=bool(flags & 8),
        in_bed=not bool(flags & 16),
        activity=bool(flags & 32),
        held=bool(flags & 64),
        inside=bool(flags & 128),
        depth=depth,
        x_cm=x,
        y_cm=y,
        reference=arm(17, 1),
        **{arm_name: arm(29, 2), arm_name + "_center": center},
    )


def eligible(row):
    return all(row[k] for k in ("locked", "present", "in_bed", "inside"))


def summarize(rows, boot, start, end):
    """Count emitted packets, never cached classifier state or confidence 50."""
    times = [start] + [r["t"] for r in rows if start <= r["t"] <= end] + [end]
    gaps = [b - a for a, b in zip(times, times[1:])]
    restarts = sum(b["frame"] <= a["frame"] for a, b in zip(rows, rows[1:]))
    timed = [r for r in rows if start <= r["t"] <= end]
    result = dict(
        samples=len(timed),
        ready_prefix=sum(boot <= r["t"] < start for r in rows),
        max_gap_seconds=round(max(gaps), 3),
        restarts=restarts,
        fresh=bool(timed) and max(gaps) <= 10 and not restarts,
    )
    updates = [r for r in timed if r["frame"] % 16 == 0]
    result.update(
        updates=len(updates),
        locked=sum(r["locked"] for r in updates),
        present=sum(r["present"] for r in updates),
        held=sum(r["held"] for r in updates),
    )
    result["eligible_updates"] = sum(eligible(r) for r in updates)
    for arm in (
        "reference",
        "cardiac" if any("cardiac" in r for r in rows) else "uniform",
    ):
        sent = [r[arm] for r in timed if r[arm]["emitted"]]
        usable = [r[arm] for r in timed if r[arm]["emitted"] and eligible(r)]
        item = result[arm] = dict(packets=len(sent), eligible_packets=len(usable))
        for rate in ("heart", "breath"):
            item[rate] = [
                r[rate]
                for r in usable
                if 2 <= r["stage"] <= 5 and r[rate] and r[rate + "_confidence"] == 100
            ]
    return result


def decode_gate(frame, data):
    """SGA1 freezes the 128-byte area input and 36 bytes of decision state."""
    import math

    if len(data) != 168 or struct.unpack_from("<I", data)[0] != 20:
        raise ValueError("invalid sleep area state")
    checksum = frame
    for byte in data[:-4]:
        checksum = ((checksum ^ byte) * 16777619) & 0xFFFFFFFF
    if checksum != struct.unpack_from("<I", data, 164)[0]:
        raise ValueError("sleep gate checksum mismatch")
    (
        variation,
        threshold,
        active,
        below,
        stable,
        absence,
        acquired_frames,
        inside,
        outside,
        near,
        flags,
        mode,
        evidence,
        bed,
        last_absence,
    ) = struct.unpack_from("<5f5H4BH", data, 128)
    (
        locked_before,
        present_before,
        after_bed,
        after_timeout,
        area,
        locked,
        present,
        ever,
    ) = (bool(flags & (1 << bit)) for bit in range(8))
    # A previous presence is needed for an area loss to release the lock.
    reason = None
    if locked_before and not locked:
        reason = (
            "bed_exit"
            if not after_bed
            else "tracking_timeout"
            if not after_timeout
            else "area"
        )
    limit, energy = struct.unpack_from("<H2xf", data, 116)
    # A zero-filled initial energy window can give 0/0. Keep raw bits for replay.
    return dict(
        frame=frame,
        area_input_hex=data[:128].hex(),
        energy=energy,
        variation=variation if math.isfinite(variation) else None,
        threshold=threshold,
        active_frames=int(active),
        below_threshold=int(below),
        stable_frames=int(stable),
        departure_limit=limit,
        absence_frames=absence,
        last_absence_frames=last_absence,
        acquired_frames=acquired_frames,
        departure_evidence=evidence,
        mode=mode,
        inside_points=inside,
        outside_points=outside,
        near_points=near,
        bed_status=bed,
        locked_before=locked_before,
        present_before=present_before,
        after_bed=after_bed,
        after_timeout=after_timeout,
        area_present=area,
        locked=locked,
        present=present,
        ever_acquired=ever,
        release=reason,
    )


class GateStream:
    """One bounded assembly per boot. A release can preempt a periodic sample."""

    def __init__(self):
        self.frame = None
        self.parts = {}
        self.last = None
        self.errors = 0

    def feed(self, payload, stamp):
        frame, index = struct.unpack_from("<II", payload, 9)
        if index >= 6 or self.last and self.last["frame"] == frame:
            return
        if self.frame != frame:
            self.frame = frame
            self.parts.clear()
        self.parts[index] = payload[17:]
        if len(self.parts) == 6:
            try:
                self.last = decode_gate(
                    frame, b"".join(self.parts[i] for i in range(6))
                )
                self.last["t"] = stamp
            except ValueError:
                self.errors += 1


def gate_summary(rows, first, last):
    """Align the gate to RF frames. Fragment delivery may finish after the cue window."""
    selected = [row for row in rows if first <= row["frame"] <= last]
    releases = [
        {
            key: row[key]
            for key in (
                "frame",
                "release",
                "variation",
                "threshold",
                "below_threshold",
                "departure_limit",
                "active_frames",
                "stable_frames",
                "absence_frames",
                "departure_evidence",
                "mode",
            )
        }
        for row in selected
        if row["release"]
    ]
    return dict(
        snapshots=len(selected),
        present=sum(r["present"] for r in selected),
        releases=releases,
    )
