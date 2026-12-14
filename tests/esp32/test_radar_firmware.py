"""Radar firmware container and the on-device updater, on the host.

The container tests compare the C++ reader with an independent Python implementation of the
format written here from its specification; the updater runs against a simulated loader.
"""

import random
import struct
import subprocess
import zlib

import pytest

from tests.support import COMPONENT, CXX, CXX_FLAGS, ROOT
from tests.esp32.test_component import HERE, INCLUDES

REAL = ROOT / ".tools/id-v1000/package"


def build_container(
    segments,
    *,
    version=1000,
    bank_size=0x4000,
    loader=(0, 0),
    magic=b"FP2F",
    format=1,
    reserved=0,
    count=None,
    fix_crc=True,
    crc_delta=0,
):
    """segments: [(bank_offset, data)]; identical data shares one blob. Table order is as given."""
    table_end = 32 + 12 * len(segments)
    blobs, placed, rows = b"", {}, []
    for bank_offset, data in segments:
        if data not in placed:
            placed[data] = table_end + len(blobs)
            blobs += data
        rows.append(struct.pack("<III", bank_offset, placed[data], len(data)))
    body = b"".join(rows) + blobs
    crc = (zlib.crc32(body) + crc_delta) & 0xFFFFFFFF
    header = struct.pack(
        "<4sHHIIIIII",
        magic,
        format,
        len(segments) if count is None else count,
        version,
        bank_size,
        loader[0],
        loader[1],
        crc,
        reserved,
    )
    return header + body


def expand(segments, generation, bank_size):
    bank = bytearray(b"\xff" * bank_size)
    bank[0:16] = struct.pack(
        "<IIII", 0x52325046, generation, generation ^ 0xFFFFFFFF, 0x52325046
    )
    for bank_offset, data in segments:
        bank[bank_offset : bank_offset + len(data)] = data
    return bytes(bank)


def random_segments(rng, bank_size, count):
    """Disjoint segments past the manifest, some sharing the same data."""
    cuts = sorted(rng.sample(range(16, bank_size), 2 * count))
    shared = bytes(rng.randrange(256) for _ in range(300))
    segments = []
    for start, stop in zip(cuts[::2], cuts[1::2]):
        length = stop - start
        if rng.random() < 0.3:
            data = (shared * (length // len(shared) + 1))[:length]
        else:
            data = bytes(rng.randrange(256) for _ in range(length))
        segments.append((start, data))
    return segments


@pytest.fixture(scope="module")
def firmware_tool(tmp_path_factory):
    program = tmp_path_factory.mktemp("firmware") / "radar_firmware"
    subprocess.run(
        [
            CXX,
            *CXX_FLAGS,
            *INCLUDES,
            str(HERE / "radar_firmware_harness.cpp"),
            str(COMPONENT / "radar_firmware.cpp"),
            "-o",
            str(program),
        ],
        check=True,
    )

    def tool(*arguments):
        result = subprocess.run(
            [str(program), *map(str, arguments)], capture_output=True
        )
        return result

    return tool


def test_container_expands_like_the_specification(firmware_tool, tmp_path):
    rng = random.Random(20260802)
    for round_ in range(6):
        bank_size = 512 * rng.randrange(4, 40)
        segments = random_segments(rng, bank_size, rng.randrange(1, 12))
        generation = rng.choice([1, 2, 7, 2048, 0x12345678])
        loader = (rng.randrange(0, 100), rng.randrange(0, 100))
        path = tmp_path / f"{round_}.bin"
        path.write_bytes(
            build_container(
                segments, version=1000 + round_, bank_size=bank_size, loader=loader
            )
        )
        reference = expand(segments, generation, bank_size)
        opened = firmware_tool("open", path).stdout.decode().split()
        assert opened == ["ok", str(1000 + round_), str(bank_size), *map(str, loader)]
        for chunk in (1, 7, 512, 4096, bank_size):
            assert (
                firmware_tool("dump", path, generation, chunk).stdout == reference
            ), (round_, chunk)
        for _ in range(60):
            offset = rng.randrange(0, bank_size + 1)
            count = rng.randrange(0, min(700, bank_size - offset) + 1)
            got = firmware_tool("slice", path, generation, offset, count).stdout
            assert got == reference[offset : offset + count], (offset, count)
        assert int(firmware_tool("crc", path, generation).stdout, 16) == zlib.crc32(
            reference
        )
        # Reads past the end are refused.
        assert (
            firmware_tool("slice", path, generation, bank_size, 1).stdout == b"range"
        )
        assert (
            firmware_tool("slice", path, generation, bank_size + 1, 0).stdout == b"range"
        )
    # The generation only changes the manifest.
    a = firmware_tool("dump", path, 1, 512).stdout
    b = firmware_tool("dump", path, 2, 512).stdout
    assert a[16:] == b[16:] and a[:16] != b[:16]


def good():
    return [(16, b"\x01" * 100), (200, b"\x02" * 50), (0x2000, b"\x03" * 512)]


def rejects(firmware_tool, tmp_path, blob):
    path = tmp_path / "bad.bin"
    path.write_bytes(blob)
    result = firmware_tool("open", path)
    assert result.returncode == 0, result.stderr
    return result.stdout.decode().strip() == "rejected"


def test_valid_container_opens(firmware_tool, tmp_path):
    assert not rejects(firmware_tool, tmp_path, build_container(good()))


def test_malformed_containers_are_rejected(firmware_tool, tmp_path):
    blob = build_container(good())
    cases = {
        "empty": b"",
        "short": blob[:31],
        "magic": build_container(good(), magic=b"FP2X"),
        "format": build_container(good(), format=2),
        "format 0": build_container(good(), format=0),
        "reserved": build_container(good(), reserved=1),
        "no segments": build_container([]),
        "count too large": build_container(good(), count=4000),
        "count beyond table": build_container(good(), count=4),
        "bank not block multiple": build_container(good(), bank_size=0x4001),
        "bank zero": build_container(good(), bank_size=0),
        "bank huge": build_container(good(), bank_size=0x800000),
        "crc": build_container(good(), crc_delta=1),
        "payload bit flip": blob[:-1] + bytes([blob[-1] ^ 1]),
        "truncated": blob[:-1],
        "trailing byte": blob + b"\x00",
        "loader outside file": build_container(good(), loader=(len(blob), 1)),
        "segment covers manifest": build_container([(15, b"\x00" * 10)]),
        "segment at zero": build_container([(0, b"\x00" * 10)]),
        "segments overlap": build_container([(16, b"\x00" * 100), (115, b"\x00" * 10)]),
        "segments unsorted": build_container([(200, b"\x00" * 10), (16, b"\x00" * 10)]),
        "segment past bank": build_container([(0x3FF0, b"\x00" * 32)]),
        "segment ends after bank by one": build_container([(0x3FFF, b"\x00" * 2)]),
        "zero length": build_container([(16, b"")]),
    }
    for name, candidate in cases.items():
        assert rejects(firmware_tool, tmp_path, candidate), name
    # Data pointing outside the file or into the table (CRC recomputed, so only the table is wrong).
    for field, value in ((1, 0), (1, 10**6), (1, 40)):
        table = bytearray(blob[32 : 32 + 36])
        struct.pack_into("<I", table, 4 + field * 0, value)
        broken = bytearray(blob)
        broken[32 : 32 + 36] = table
        struct.pack_into("<I", broken, 24, zlib.crc32(bytes(broken[32:])))
        assert rejects(firmware_tool, tmp_path, bytes(broken)), value
    # Length running past the end of the file.
    broken = bytearray(blob)
    struct.pack_into("<I", broken, 32 + 8, 10**5)
    struct.pack_into("<I", broken, 24, zlib.crc32(bytes(broken[32:])))
    assert rejects(firmware_tool, tmp_path, bytes(broken))


def test_updater_against_a_simulated_loader(tmp_path):
    rng = random.Random(7)
    segments = random_segments(rng, 0x2000, 5)
    container = tmp_path / "firmware.bin"
    container.write_bytes(build_container(segments, version=1000, bank_size=0x2000))
    program = tmp_path / "updater"
    subprocess.run(
        [
            CXX,
            *CXX_FLAGS,
            *INCLUDES,
            str(HERE / "radar_updater_harness.cpp"),
            *[str(COMPONENT / (name + ".cpp")) for name in ("radar_updater", "radar_firmware", "radar_trial")],
            "-o",
            str(program),
        ],
        check=True,
    )
    result = subprocess.run([str(program), str(container)], capture_output=True)
    assert result.returncode == 0, result.stderr.decode()
    assert b"updater checks passed" in result.stdout


@pytest.mark.skipif(
    not (REAL / "radar-firmware.bin").is_file() or not (REAL / "bank.bin").is_file(),
    reason="no built radar firmware in .tools/id-v1000/package",
)
def test_real_firmware_expands_to_the_real_bank(firmware_tool):
    bank = (REAL / "bank.bin").read_bytes()
    manifest = struct.unpack_from("<IIII", bank)
    assert manifest[0] == manifest[3] == 0x52325046
    assert manifest[1] ^ manifest[2] == 0xFFFFFFFF
    path = REAL / "radar-firmware.bin"
    opened = firmware_tool("open", path).stdout.decode().split()
    assert opened[0] == "ok" and int(opened[2]) == len(bank)
    assert firmware_tool("dump", path, manifest[1], 4096).stdout == bank
    assert int(firmware_tool("crc", path, manifest[1]).stdout, 16) == zlib.crc32(bank)
