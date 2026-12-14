#!/usr/bin/env python3
"""Pack the single radar firmware file the ESP32 installs from.

All little-endian, format 1:
  header (32 bytes): b"FP2F", u16 format, u16 segment_count, u32 firmware_version,
    u32 bank_size, u32 loader_offset, u32 loader_size, u32 payload_crc32, u32 reserved
  segment table: segment_count x (u32 bank_offset, u32 data_offset, u32 length)
  data: the loader blob, then the blobs the segments refer to.
Expansion: a bank_size buffer of 0xFF, bytes [0,16) the release header for the chosen
generation, then each segment copied to its bank_offset. Segments may share data, which
stores TI's radio image once instead of once per application.
"""

import argparse
from pathlib import Path
import re
import struct
import sys
import zlib

from tools.release.pack_radar_release import BANK_SIZE, MAGIC, SLOT_OFFSETS

ROOT = Path(__file__).resolve().parents[2]
VERSION_HEADER = ROOT / "contracts/release/radar_release_wire.h"
FILE_MAGIC = b"FP2F"
FORMAT = 1
HEADER = struct.Struct("<4sHHIIIIII")
SEGMENT = struct.Struct("<III")
RELEASE_HEADER_SIZE = 16


def firmware_version():
    text = VERSION_HEADER.read_text()
    found = re.search(r"\bFP2_RADAR_FIRMWARE_VERSION\s*=\s*(\d+)", text)
    if not found:
        raise ValueError("FP2_RADAR_FIRMWARE_VERSION not found in " + str(VERSION_HEADER))
    return int(found.group(1))


def _trim(data):
    return data.strip(b"\xff")


def pack(bank, loader, radio, version=None, bank_size=BANK_SIZE):
    """Build the container from an expanded bank, the loader blob and the shared radio image."""
    if version is None:
        version = firmware_version()
    if len(bank) != bank_size:
        raise ValueError("bank must be exactly bank_size bytes")
    starts = sorted(SLOT_OFFSETS.values())
    ends = [*starts[1:], bank_size]
    segments = []  # (bank_offset, data bytes or radio marker)
    for start, end in zip(starts, ends, strict=True):
        region = bank[start:end]
        if region.count(radio) != 1 or region.find(radio) < 0:
            raise ValueError(f"radio image must appear exactly once in slot {start:#x}")
        at = region.find(radio)
        for offset, part in ((0, region[:at]), (at + len(radio), region[at + len(radio) :])):
            lead = len(part) - len(part.lstrip(b"\xff"))
            body = _trim(part)
            if body:
                segments.append((start + offset + lead, body))
        segments.append((start + at, radio))
    segments.sort(key=lambda item: item[0])
    table_size = len(segments) * SEGMENT.size
    cursor = HEADER.size + table_size
    loader_offset = cursor
    cursor += len(loader)
    radio_offset = cursor
    cursor += len(radio)
    rows, literals = [], []
    for bank_offset, blob in segments:
        if blob is radio:
            rows.append((bank_offset, radio_offset, len(radio)))
        else:
            rows.append((bank_offset, cursor, len(blob)))
            literals.append(blob)
            cursor += len(blob)
    body = (
        b"".join(SEGMENT.pack(*row) for row in rows) + loader + radio + b"".join(literals)
    )
    crc = zlib.crc32(body)
    header = HEADER.pack(
        FILE_MAGIC, FORMAT, len(rows), version, bank_size, loader_offset, len(loader), crc, 0
    )
    container = header + body
    _check(container)
    return container


def pack_package(package_dir):
    package = Path(package_dir)
    return pack(
        (package / "bank.bin").read_bytes(),
        (package / "loader.mstr").read_bytes(),
        (package / "radarss.rprc").read_bytes(),
    )


def _parse(container):
    if len(container) < HEADER.size:
        raise ValueError("file shorter than the header")
    (magic, fmt, count, version, bank_size, loader_offset, loader_size, crc, reserved) = (
        HEADER.unpack_from(container)
    )
    if magic != FILE_MAGIC or fmt != FORMAT or reserved != 0:
        raise ValueError("not a version 1 radar firmware file")
    table_end = HEADER.size + count * SEGMENT.size
    if table_end > len(container):
        raise ValueError("segment table exceeds the file")
    rows = [SEGMENT.unpack_from(container, HEADER.size + i * SEGMENT.size) for i in range(count)]
    return dict(
        version=version,
        bank_size=bank_size,
        loader_offset=loader_offset,
        loader_size=loader_size,
        crc=crc,
        segments=rows,
        table_end=table_end,
    )


def _check(container):
    info = _parse(container)
    if zlib.crc32(container[HEADER.size :]) != info["crc"]:
        raise ValueError("payload crc32 mismatch")
    size = len(container)
    if not (
        info["table_end"] <= info["loader_offset"]
        and info["loader_offset"] + info["loader_size"] <= size
    ):
        raise ValueError("loader lies outside the data area")
    end = RELEASE_HEADER_SIZE
    for bank_offset, data_offset, length in info["segments"]:
        if bank_offset < RELEASE_HEADER_SIZE:
            raise ValueError("segment covers the release header")
        if bank_offset < end:
            raise ValueError("segments overlap or are not sorted by bank offset")
        if bank_offset + length > info["bank_size"]:
            raise ValueError("segment exceeds the bank")
        if data_offset < info["table_end"] or data_offset + length > size:
            raise ValueError("segment data lies outside the data area")
        end = bank_offset + length
    return info


def expand(container, generation):
    info = _check(container)
    if not 0 <= generation <= 0xFFFFFFFF:
        raise ValueError("generation out of range")
    bank = bytearray(b"\xff" * info["bank_size"])
    struct.pack_into("<4I", bank, 0, MAGIC, generation, generation ^ 0xFFFFFFFF, MAGIC)
    for bank_offset, data_offset, length in info["segments"]:
        bank[bank_offset : bank_offset + length] = container[data_offset : data_offset + length]
    return bytes(bank)


def inspect(container):
    info = _parse(container)
    try:
        _check(container)
        crc_ok = True
    except ValueError as error:
        crc_ok = False if "crc" in str(error) else None
        if crc_ok is None:
            raise
    return dict(
        version=info["version"],
        size=len(container),
        bank_size=info["bank_size"],
        loader=dict(offset=info["loader_offset"], size=info["loader_size"]),
        segment_count=len(info["segments"]),
        segments=[
            dict(bank_offset=b, data_offset=d, length=n) for b, d, n in info["segments"]
        ],
        crc_ok=crc_ok,
    )


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--package-dir")
    parser.add_argument("--output")
    parser.add_argument("--inspect")
    args = parser.parse_args(argv)
    if args.inspect:
        report = inspect(Path(args.inspect).read_bytes())
        segments = report.pop("segments")
        for key, value in report.items():
            print(f"{key}: {value}")
        for segment in segments:
            print(
                "  bank {bank_offset:#08x} data {data_offset:#08x} length {length}".format(
                    **segment
                )
            )
        return 0 if report["crc_ok"] else 1
    if not (args.package_dir and args.output):
        parser.error("give --package-dir and --output, or --inspect")
    data = pack_package(args.package_dir)
    Path(args.output).write_bytes(data)
    print(f"{args.output}: {len(data)} bytes")
    return 0


if __name__ == "__main__":
    sys.exit(main())
