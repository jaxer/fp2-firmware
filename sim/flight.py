"""Exact capture-MSS ARM replay of the bounded pre-event flight ring.

Uses the MSS RPRC saved from the actual flash readback, not a newly built tracker.
No device, flash dump, native ABI casts or warm-up guesses are involved.
"""

import argparse
import json
from pathlib import Path
import struct

MAGIC = 0x31524C46
HEADER = 512
ROW = 64


def decode(data):
    if len(data) < HEADER:
        raise ValueError("truncated MSS flight header")
    values = struct.unpack_from("<20I", data)
    names = "magic version bytes crc32 header_bytes state_bytes ring_bytes frames first_frame last_frame event_frame event_bits replay_entry tracker config host workspace background model model_bytes".split()
    h = dict(zip(names, values))
    if h["magic"] != MAGIC or h["version"] != 1 or h["header_bytes"] != HEADER:
        raise ValueError("unsupported MSS flight format")
    if (
        not HEADER <= h["bytes"] <= len(data) <= 0x20000
        or h["state_bytes"] > 61440
        or h["ring_bytes"] > 8192
    ):
        raise ValueError("invalid MSS flight lengths")
    if h["bytes"] != HEADER + h["state_bytes"] + h["ring_bytes"] + h["model_bytes"]:
        raise ValueError("inconsistent MSS flight lengths")
    spans = [struct.unpack_from("<2I", data, 80 + 8 * i) for i in range(8)]
    if sum(n for _, n in spans) != h["state_bytes"]:
        raise ValueError("MSS span lengths differ")
    for address, size in spans:
        if size and not 0x08000000 <= address < address + size <= 0x08030000:
            raise ValueError("MSS state span outside TCMB")
    h["spans"] = spans
    h["counters"] = list(struct.unpack_from("<8I", data, 144))
    state = bytearray(data[HEADER : HEADER + h["state_bytes"]])
    cursor = HEADER + h["state_bytes"]
    end = cursor + h["ring_bytes"]
    rows = []
    while cursor < end:
        row = data[cursor : cursor + ROW]
        if len(row) != ROW:
            raise ValueError("truncated MSS row")
        (
            size,
            undo,
            frame,
            dynamic,
            static,
            clock,
            flags,
            events,
            count,
            occupied,
            zones,
            active,
        ) = struct.unpack_from("<12I", row)
        if dynamic + static > 130 or count > 16 or flags & ~7 or occupied > 1:
            raise ValueError("invalid MSS row counts/flags")
        if (
            size != ROW + undo + 20 * (dynamic + static) + 24 * count
            or cursor + size > end
        ):
            raise ValueError("invalid MSS row length")
        at = cursor + ROW
        delta = []
        limit = at + undo
        while at < limit:
            if at + 4 > limit:
                raise ValueError("truncated MSS undo delta")
            offset, n = struct.unpack_from("<2H", data, at)
            at += 4
            if not n or offset + n > len(state) or at + n > limit:
                raise ValueError("bad MSS undo delta")
            delta.append((offset, data[at : at + n]))
            at += n
        points = data[at : at + 20 * (dynamic + static)]
        at += len(points)
        rows.append(
            dict(
                frame=frame,
                clock_ms=clock,
                flags=flags,
                events=events,
                row=row,
                undo=delta,
                points=points,
                tracks=data[at : cursor + size],
            )
        )
        cursor += size
    if (
        len(rows) != h["frames"]
        or not rows
        or (rows[0]["frame"], rows[-1]["frame"]) != (h["first_frame"], h["last_frame"])
    ):
        raise ValueError("MSS flight frame index differs")
    model = data[end : end + h["model_bytes"]]
    return h, state, rows, model


def replay(data, rprc, *, observer=None):
    from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, arm_const as arm

    h, state, rows, model = decode(data)
    if (
        h["model_bytes"]
        and not 0x08000000 <= h["model"] < h["model"] + h["model_bytes"] <= 0x08030000
    ):
        raise ValueError("MSS model outside TCMB")
    u = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
    for address, size in ((0, 0x40000), (0x08000000, 0x30000), (0x30000000, 0x100000)):
        u.mem_map(address, size)
    from tools.release.rprc import sections

    _, loads = sections(rprc)
    for address, content in loads:
        size = len(content)
        if not (
            address + size <= 0x40000
            or 0x08000000 <= address < address + size <= 0x08030000
        ):
            raise ValueError("captured MSS section outside TCM")
        u.mem_write(address, content)
    if not 0 <= h["replay_entry"] < 0x40000:
        raise ValueError("MSS replay entry outside code")
    u.reg_write(arm.UC_ARM_REG_C1_C0_2, 0xF << 20)
    u.reg_write(arm.UC_ARM_REG_FPEXC, 1 << 30)
    # Reverse undo restores each exact pre-frame state. Copy external changes
    # (UART configuration, counters, calibration) along with tracker history.
    checked = []
    for row in reversed(rows):
        offset = 0
        for address, size in h["spans"]:
            if size:
                u.mem_write(address, bytes(state[offset : offset + size]))
            offset += size
        if model:
            u.mem_write(h["model"], model)
        if row["flags"] & 2:
            raise ValueError(
                "device rejected a flight input; exact MSS replay unavailable"
            )
        base = 0x30000000
        input_row = base + 0x100
        points = base + 0x200
        output = base + 0x2000
        tracks = base + 0x2100
        stop = base + 0xF0000
        u.mem_write(input_row, row["row"])
        u.mem_write(points, row["points"] or bytes(20))
        u.mem_write(output, bytes(64 + 512))
        u.mem_write(
            base,
            struct.pack(
                "<9I",
                h["tracker"],
                h["config"],
                h["host"],
                h["workspace"],
                h["background"],
                input_row,
                points,
                output,
                tracks,
            ),
        )
        u.reg_write(arm.UC_ARM_REG_SP, base + 0xE0000)
        u.reg_write(arm.UC_ARM_REG_LR, stop | 1)
        u.reg_write(arm.UC_ARM_REG_R0, base)
        u.emu_start(h["replay_entry"] | 1, stop, count=20000000, timeout=5000000)
        if u.reg_read(arm.UC_ARM_REG_PC) != stop or not u.reg_read(arm.UC_ARM_REG_R0):
            raise ValueError(
                f"MSS flight frame {row['frame']}: replay did not complete"
            )
        if (
            bytes(u.mem_read(output + 32, 32)) != row["row"][32:64]
            or bytes(u.mem_read(tracks, len(row["tracks"]))) != row["tracks"]
        ):
            raise ValueError(
                f"MSS flight frame {row['frame']}: track/presence/zone decision differs"
            )
        if observer is not None:
            observer(u, h, row)
        checked.append(row["frame"])
        for at, old in row["undo"]:
            state[at : at + len(old)] = old
    return dict(
        identical=True,
        frames=len(checked),
        first_frame=h["first_frame"],
        last_frame=h["last_frame"],
        seconds=(rows[-1]["clock_ms"] - rows[0]["clock_ms"]) / 1000,
        event_frame=h["event_frame"],
        event_bits=h["event_bits"],
        scope="Exact captured MSS ARM image; complete inputs and pre-frame state; tracks/presence/zones",
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("recording", type=Path)
    a = p.parse_args()
    result = replay(
        (a.recording / "mss-flight.bin").read_bytes(),
        (a.recording / "mss.rprc").read_bytes(),
    )
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
