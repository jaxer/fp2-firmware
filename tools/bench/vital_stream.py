"""Decode the immutable SVH1 prefix. No interpolation or cross-boot assembly."""

import struct

from .word_stream import word_hash

FRAMES, CHANGES, PARTS = 864, 16, 11
MOTION = FRAMES + CHANGES
GROUPS = (MOTION + 32) // 8
MAGIC = int.from_bytes(b"SVH1", "little")


class ParityStream:
    def __init__(self):
        self.data = {}
        self.corrupt = 0
        self.conflict = False

    def feed(self, payload):
        if len(payload) != 45 or payload[:5] != b"\x01\x17\x06\x00\x28":
            self.corrupt += 1
            return
        magic, index, checksum, *words = struct.unpack_from("<10I", payload, 5)
        if (
            magic != self.magic
            or index >= self.groups * 9 * self.parts
            or checksum != word_hash([magic, index, *words])
        ):
            self.corrupt += 1
            return
        if self.data.setdefault(index, words) != words:
            self.conflict = True

    def rows(self):
        if self.conflict:
            raise ValueError("conflicting vital packets, possible radar restart")
        if not self.data:
            raise ValueError("no vital history on this boot")
        rows = [[] for _ in range(self.groups * 8)]
        recovered = 0
        for group in range(self.groups):
            for part in range(self.parts):
                stripe = [
                    self.data.get((9 * group + i) * self.parts + part) for i in range(9)
                ]
                missing = [i for i in range(8) if stripe[i] is None]
                if missing:
                    if len(missing) != 1 or stripe[8] is None:
                        raise ValueError(
                            f"incomplete vital group {group}, part {part}, {len(self.data)} chunks"
                        )
                    words = [0] * 7
                    for block in stripe:
                        if block is not None:
                            for j, value in enumerate(block):
                                words[j] ^= value
                    stripe[missing[0]] = words
                    recovered += 1
                for i, block in enumerate(stripe[:8]):
                    rows[8 * group + i].extend(block)
        return rows, recovered


class VitalStream(ParityStream):
    magic, groups, parts = MAGIC, GROUPS, PARTS

    def finish(self):
        rows, recovered = self.rows()
        changes = []
        previous, samples = 15, 0
        for frame, row in enumerate(rows[:FRAMES], 1):
            if row[-1] != word_hash(row[:-1]) or row[60] != frame:
                raise ValueError(f"bad SVH1 row checksum or order at {frame}")
            center, new, depth = row[61] & 255, (row[61] >> 8) & 255, row[61] >> 16
            samples = min(300, samples + 1)
            if center != previous or depth != samples or not 2 <= new <= 35:
                raise ValueError(f"discontinuous SVH1 range or depth at {frame}")
            if center != new:
                if frame % 16 == 0:
                    raise ValueError(f"range moved on projection frame {frame}")
                changes.append(frame)
                samples = 0
            previous = new
        if len(changes) > CHANGES:
            raise ValueError("SVH1 change log overflow")
        for i, row in enumerate(rows[FRAMES:MOTION]):
            if i < len(changes):
                if row[60] != changes[i] or row[-1] != word_hash(row[:-1]):
                    raise ValueError("invalid SVH1 switch record")
            elif any(row):
                raise ValueError("unexpected SVH1 switch record")
        for i, row in enumerate(rows[MOTION:]):
            if row[64] != 97 + 96 * (i // 4) or row[-1] != word_hash(row[:-1]):
                raise ValueError(f"invalid SVH1 motion input {i}")
        return (
            b"".join(struct.pack("<77I", *r) for r in rows),
            dict(
                frames=FRAMES,
                changes=changes,
                recovered=recovered,
                chunks=len(self.data),
                corrupt=self.corrupt,
            ),
        )


class QuietStream(ParityStream):
    """SVQ1 stores the 60 post-BPM IQ16 cells before range history projection."""

    magic = int.from_bytes(b"SVQ1", "little")
    groups, parts = 216, 9

    def finish(self):
        rows, recovered = self.rows()
        start = rows[0][60]
        changes = []
        previous = None
        for offset, row in enumerate(rows):
            frame, control, checksum = row[60:]
            if not start or frame != start + offset or checksum != word_hash(row[:-1]):
                raise ValueError(f"bad SVQ1 checksum or frame order at row {offset}")
            center = control & 255
            depth = (control >> 8) & 1023
            if not 2 <= center <= 125 or not 1 <= depth <= 300:
                raise ValueError(f"bad SVQ1 range or ring depth at frame {frame}")
            if previous:
                last, prior = previous
                if center != last:
                    changes.append(frame)
                if depth != (1 if center != last else min(300, prior + 1)):
                    raise ValueError(f"discontinuous SVQ1 history at frame {frame}")
            previous = center, depth
        return (
            b"".join(struct.pack("<63I", *row) for row in rows),
            dict(
                frames=len(rows),
                first_frame=start,
                last_frame=rows[-1][60],
                changes=changes,
                recovered=recovered,
                chunks=len(self.data),
                corrupt=self.corrupt,
            ),
        )


class TrackerStream(ParityStream):
    """SVT1 carries the four independent TX1 samples plus the SVQ1 row tag."""

    magic = int.from_bytes(b"SVT1", "little")
    groups, parts = 216, 1

    def finish(self, primary):
        rows, recovered = self.rows()
        if len(primary) != 252 * len(rows):
            raise ValueError("missing primary rows for tracker IQ")
        bins = []
        for i, row in enumerate(rows):
            if tuple(row[4:]) != struct.unpack_from("<3I", primary, 252 * i + 240):
                raise ValueError(f"tracker IQ does not match primary row {i}")
            tracked = 1 + (row[5] >> 27)
            bins.append(tracked)
            # When the two views overlap, the second BPM chirp in the
            # primary observation proves the independent tap word for word.
            offset = tracked - (row[5] & 255) + 2
            if 0 <= offset < 5:
                for rx, lane in enumerate((11, 7, 10, 6)):
                    raw = struct.unpack("<hh", struct.pack("<I", row[rx]))
                    iq = struct.unpack_from(
                        "<HH", primary, 252 * i + 4 * (offset * 12 + lane)
                    )
                    sign = -1 if rx & 1 else 1
                    if iq != tuple((sign * v) & 65535 for v in raw):
                        raise ValueError(f"TX1 mismatch at row {i}, RX {rx}")
        return (
            b"".join(struct.pack("<7I", *row) for row in rows),
            dict(
                frames=len(rows),
                first_frame=rows[0][4],
                last_frame=rows[-1][4],
                bins=sorted(set(bins)),
                recovered=recovered,
                chunks=len(self.data),
                corrupt=self.corrupt,
            ),
        )
