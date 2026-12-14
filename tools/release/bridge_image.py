"""Pure acceptance and ROM transfer plan for this project's bounded ESP32 RAM bridge.

These are runtime upload bounds, not the bridge linker's stricter allocation.
No serial port, flash operation, receipt IO or live transport belongs here.
"""

import struct

IRAM = (0x40090000, 0x40094000)
DRAM = (0x3FFB0000, 0x3FFB2000)
BLOCK = 512


def elf_segments(raw):
    if len(raw) < 52 or raw[:7] != b"\x7fELF\x01\x01\x01":
        raise ValueError("requires little-endian ELF32")
    h = struct.unpack_from("<16sHHIIIIIHHHHHH", raw)
    _, kind, machine, version, entry, phoff, _, _, ehsize, phsize, count, *_ = h
    if (
        kind != 2
        or machine != 94
        or version != 1
        or ehsize != 52
        or phsize != 32
        or not 1 <= count <= 8
    ):
        raise ValueError("requires bounded executable Xtensa ELF")
    if phoff + count * phsize > len(raw) or entry != IRAM[0]:
        raise ValueError("unexpected RAM bridge entry/program header bounds")
    segments, extents = [], []
    for n in range(count):
        ptype, offset, virtual, physical, size, memory_size, flags, alignment = (
            struct.unpack_from("<8I", raw, phoff + n * phsize)
        )
        if ptype != 1:
            continue
        if (
            virtual != physical
            or size > memory_size
            or offset + size > len(raw)
            or not memory_size
            or not any(
                lo <= virtual < virtual + memory_size <= hi for lo, hi in (IRAM, DRAM)
            )
        ):
            raise ValueError("segment outside exact bridge RAM ranges")
        if any(
            virtual < end and virtual + memory_size > start for start, end in extents
        ):
            raise ValueError("overlapping bridge segments")
        extents.append((virtual, virtual + memory_size))
        if size:
            segments.append(
                {
                    "address": virtual,
                    "memory_size": memory_size,
                    "flags": flags,
                    "data": raw[offset : offset + size],
                }
            )
    if not segments or not any(
        s["address"] <= entry < s["address"] + len(s["data"]) and s["flags"] & 1
        for s in segments
    ):
        raise ValueError("entry not backed by executable RAM bytes")
    return entry, segments


def memory_commands(entry, segments):
    commands = []
    for segment in segments:
        # ROM memcpy uses byte/halfword tails for odd lengths. ESP32's IRAM
        # pool accepts word stores only; standard ESP images pad segments too.
        data = segment["data"] + bytes(-len(segment["data"]) % 4)
        address = segment["address"]
        if address % 4 or not any(
            lo <= address < address + len(data) <= hi for lo, hi in (IRAM, DRAM)
        ):
            raise ValueError("padded RAM transfer exceeds aligned bridge bounds")
        commands.append(
            (
                5,
                struct.pack(
                    "<IIII",
                    len(data),
                    (len(data) + BLOCK - 1) // BLOCK,
                    BLOCK,
                    segment["address"],
                ),
                0,
                True,
            )
        )
        for seq, start in enumerate(range(0, len(data), BLOCK)):
            chunk = data[start : start + BLOCK]
            checksum = 0xEF
            for byte in chunk:
                checksum ^= byte
            commands.append(
                (7, struct.pack("<IIII", len(chunk), seq, 0, 0) + chunk, checksum, True)
            )
    # Avoid a SLIP reader buffering away the bridge's immediately emitted banner.
    commands.append((6, struct.pack("<II", 0, entry), 0, False))
    return commands
