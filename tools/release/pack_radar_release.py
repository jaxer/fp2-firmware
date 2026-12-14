#!/usr/bin/env python3
"""Package a three-mode radar release and its separate journal arm record."""

from pathlib import Path

import argparse
from dataclasses import dataclass
import struct

from tools.release.inspect_radar_package import mstr
from tools.release.pack_radar_image import BSS, DEVICE, DSS, MSS, SHARED_BANKS
from tools.release.radar_layout import PACKAGE_OFFSETS

JOURNAL = 0x540000
BANKS = {"a": 0x550000, "b": 0x6A0000}
BANK_SIZE = 0x150000
SLOT_OFFSETS = {3: 0x10000, 8: 0x80000, 9: 0xE0000}
RECORD_SIZE = 32
MAGIC = int.from_bytes(b"FP2R", "little")


@dataclass(frozen=True)
class Release:
    bank: int
    payload: bytes
    record: int
    arm: bytes


def pack_release(bundle, bank, generation):
    if bank not in BANKS:
        raise ValueError("use bank a or b")
    if not 1 <= generation <= (BANKS["a"] - JOURNAL) // RECORD_SIZE:
        raise ValueError("generation must name a release journal record")
    payload = bytearray(b"\xff" * BANK_SIZE)
    mask = 0xFFFFFFFF
    struct.pack_into("<4I", payload, 0, MAGIC, generation, generation ^ mask, MAGIC)
    slots = tuple(SLOT_OFFSETS.values())
    offsets = (PACKAGE_OFFSETS[1], *PACKAGE_OFFSETS[3:])
    for image_offset, start, end in zip(
        offsets, slots, (*slots[1:], BANK_SIZE), strict=True
    ):
        image = mstr(bundle, image_offset)
        if (image["device_id"], image["shared_memory_allocation"]) != (
            DEVICE,
            SHARED_BANKS,
        ):
            raise ValueError(
                f"unsupported target metadata at bundle offset {image_offset:#x}"
            )
        if [int(member["core_magic"], 16) for member in image["images"]] != [
            MSS,
            BSS,
            DSS,
        ]:
            raise ValueError(f"expected MSS/BSS/DSS at bundle offset {image_offset:#x}")
        length = image["size_with_crc32"]
        if length > end - start:
            raise ValueError(
                f"application at bundle offset {image_offset:#x} exceeds its release slot"
            )
        payload[start : start + length] = bundle[image_offset : image_offset + length]

    bank_id = int(bank == "b")
    arm = struct.pack("<4I", bank_id, bank_id ^ mask, 0, 0)
    return Release(
        BANKS[bank], bytes(payload), JOURNAL + (generation - 1) * RECORD_SIZE, arm
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--application-bundle", type=Path, required=True)
    parser.add_argument("--bank", choices=tuple(BANKS), required=True)
    parser.add_argument("--generation", type=int, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    try:
        release = pack_release(
            args.application_bundle.read_bytes(), args.bank, args.generation
        )
        args.output_dir.mkdir(mode=0o700)
        (args.output_dir / "bank.bin").write_bytes(release.payload)
        (args.output_dir / "arm-record.bin").write_bytes(release.arm)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(f"Bank at {release.bank:#08x}, arm record at {release.record:#08x}")


if __name__ == "__main__":
    main()
