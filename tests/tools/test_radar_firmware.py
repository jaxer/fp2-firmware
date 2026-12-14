import os
import struct
import zlib
from pathlib import Path

import pytest

from tools.release import pack_radar_firmware as fw
from tools.release.pack_radar_release import BANK_SIZE, MAGIC, SLOT_OFFSETS

ROOT = Path(__file__).resolve().parents[2]
RADIO = bytes(range(251)) * 3
LOADER = b"LOADER-MSTR" * 10


def synthetic_bank():
    bank = bytearray(b"\xff" * BANK_SIZE)
    struct.pack_into("<4I", bank, 0, MAGIC, 5, 5 ^ 0xFFFFFFFF, MAGIC)
    for index, start in enumerate(SLOT_OFFSETS.values()):
        head = bytes([index + 1]) * 40
        tail = bytes([0x10 + index]) * 70
        image = head + RADIO + tail
        bank[start : start + len(image)] = image
    return bytes(bank)


def container(bank=None):
    return fw.pack(bank or synthetic_bank(), LOADER, RADIO, version=1000)


def reference(bank, generation):
    out = bytearray(bank)
    struct.pack_into(
        "<4I", out, 0, MAGIC, generation, generation ^ 0xFFFFFFFF, MAGIC
    )
    return bytes(out)


def rebuild(data, segments=None, loader=None):
    info = fw._parse(data)
    rows = segments if segments is not None else info["segments"]
    body = b"".join(fw.SEGMENT.pack(*row) for row in rows) + data[info["table_end"] :]
    header = fw.HEADER.pack(
        b"FP2F", 1, len(rows), 1000, BANK_SIZE, info["loader_offset"], info["loader_size"],
        zlib.crc32(body), 0,
    )
    return header + body


def test_round_trip_and_dedup():
    bank = synthetic_bank()
    data = container(bank)
    assert fw.expand(data, 7) == reference(bank, 7)
    assert len(data) < len(LOADER) + len(RADIO) + 3 * 200
    report = fw.inspect(data)
    assert report["version"] == 1000 and report["crc_ok"] and report["bank_size"] == BANK_SIZE
    assert sum(s["length"] == len(RADIO) for s in report["segments"]) == 3
    assert len({s["data_offset"] for s in report["segments"] if s["length"] == len(RADIO)}) == 1
    start = report["loader"]["offset"]
    assert data[start : start + report["loader"]["size"]] == LOADER


def test_version_comes_from_contract_header():
    assert fw.firmware_version() == 1001


def test_crc_failure():
    data = bytearray(container())
    data[-1] ^= 1
    assert fw.inspect(bytes(data))["crc_ok"] is False
    with pytest.raises(ValueError, match="crc"):
        fw.expand(bytes(data), 1)


def test_overlap_and_order_rejected():
    data = container()
    rows = fw._parse(data)["segments"]
    with pytest.raises(ValueError):
        fw.expand(rebuild(data, [rows[1], rows[0], *rows[2:]]), 1)
    first = (rows[0][0], rows[0][1], rows[0][2])
    overlapping = (rows[0][0] + 1, rows[1][1], rows[1][2])
    with pytest.raises(ValueError):
        fw.expand(rebuild(data, [first, overlapping, *rows[2:]]), 1)


def test_segment_covering_release_header_rejected():
    data = container()
    rows = fw._parse(data)["segments"]
    bad = [(8, rows[0][1], rows[0][2]), *rows[1:]]
    with pytest.raises(ValueError, match="release header"):
        fw.expand(rebuild(data, bad), 1)


def test_radio_must_appear_once_per_slot():
    bank = bytearray(synthetic_bank())
    start = list(SLOT_OFFSETS.values())[0]
    bank[start + 1000 : start + 1000 + len(RADIO)] = RADIO
    with pytest.raises(ValueError, match="exactly once"):
        fw.pack(bytes(bank), LOADER, RADIO, version=1)


def newest_package():
    explicit = os.environ.get("FP2_RADAR_PACKAGE")
    if explicit:
        return Path(explicit)
    found = sorted(
        (ROOT / ".tools").glob("*/package/bank.bin"), key=lambda p: p.stat().st_mtime
    )
    return found[-1].parent if found else None


def test_real_package_expands_to_bank():
    package = newest_package()
    if package is None or not (package / "radar-firmware.bin").exists() and not (
        package / "radarss.rprc"
    ).exists():
        pytest.skip("no built package")
    bank = (package / "bank.bin").read_bytes()
    data = fw.pack_package(package)
    generation = 3
    assert fw.expand(data, generation) == reference(bank, generation)
    assert len(data) < len(bank) * 0.6
