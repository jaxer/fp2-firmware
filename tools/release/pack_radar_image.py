#!/usr/bin/env python3
"""Build FP2 RPRC and MSTR images from linked core inputs, offline."""

from pathlib import Path

import argparse
import itertools
import struct
import zlib

from tools.release.inspect_radar_package import align, mstr, rprc
from tools.release.radar_layout import crc_words

MSS = 0x35510000
BSS = 0xB5510000
DSS = 0xD5510000
DEVICE = 55
SHARED_BANKS = 6
MEMBER_ALIGNMENT = 64
TCMA_END = 0x40000
ELF_HEADER = struct.Struct("<16sHHIIIIIHHHHHH")
ELF_LOAD = struct.Struct("<8I")


def pack_rprc(entry, sections):
    """Encode (physical load address, file bytes) pairs in load order."""
    if not 1 <= len(sections) <= 128 or not 0 <= entry < 2**32:
        raise ValueError("unsupported RPRC entry or section count")
    intervals = sorted((address, address + len(data)) for address, data in sections)
    if any(start < 0 or start >= end or end > 2**32 for start, end in intervals):
        raise ValueError("empty or out-of-range RPRC load")
    if any(left[1] > right[0] for left, right in itertools.pairwise(intervals)):
        raise ValueError("overlapping RPRC loads")
    image = bytearray(struct.pack("<4s5I", b"RPRC", entry, 0, len(sections), 1, 0))
    for address, data in sections:
        image.extend(struct.pack("<Q4I", address, len(data), 0, 0, 0))
        image.extend(data)
        image.extend(bytes(align(len(image)) - len(image)))
    return bytes(image)


def elf_to_rprc(elf, core):
    """Convert file-backed ELF load segments, preserving physical addresses."""
    if len(elf) < ELF_HEADER.size or elf[:7] != b"\x7fELF\x01\x01\x01":
        raise ValueError("requires a little-endian ELF32 program")
    header = ELF_HEADER.unpack_from(elf)
    machine = {MSS: 40, DSS: 140}[core]
    if (header[1], header[2], header[3], header[8]) != (2, machine, 1, ELF_HEADER.size):
        raise ValueError("ELF type or core architecture mismatch")
    entry, table, stride, count = header[4], header[5], header[9], header[10]
    if (
        not 1 <= count <= 128
        or stride != ELF_LOAD.size
        or table < ELF_HEADER.size
        or table + count * stride > len(elf)
    ):
        raise ValueError("invalid ELF program-header table")
    sections, executable = [], []
    for i in range(count):
        kind, offset, virtual, physical, filesz, memsz, flags, _ = ELF_LOAD.unpack_from(
            elf, table + i * stride
        )
        if kind != 1 or not filesz:
            continue
        if filesz > memsz or offset + filesz > len(elf):
            raise ValueError("invalid ELF file-backed load")
        if physical % 4:
            raise ValueError("unaligned physical load address")
        sections.append((physical, elf[offset : offset + filesz]))
        if flags & 1 and virtual == physical:
            executable.append((physical, physical + filesz))
    if entry % 4 or not any(a <= entry < b for a, b in executable):
        raise ValueError("entry must name a word-aligned, directly loaded instruction")
    if core == MSS:
        if not any(address == 0 and len(data) >= 60 for address, data in sections):
            raise ValueError("MSS requires the reset vector table at address zero")
        if any(address + len(data) > TCMA_END for address, data in sections):
            raise ValueError("MSS file-backed loads must fit entirely in TCMA")
    return pack_rprc(entry, sections)


def pack_mstr(members):
    """Encode one captured-format FP2 container from bounded RPRC members."""
    cores = tuple(core for core, image in members)
    if cores not in ((MSS,), (MSS, BSS, DSS)):
        raise ValueError("expected MSS or MSS/BSS/DSS in FP2 bootloader order")
    header_size = 24 + 32 * len(members) + 8
    package = bytearray(header_size)
    for i, (core, image) in enumerate(members):
        info = rprc(image, 0, len(image))
        if info["version_field"] != 1:
            raise ValueError("unsupported FP2 RPRC version")
        start = len(package)
        row = 24 + i * 32
        struct.pack_into("<8I", package, row, 1, core, start, 0, 0, len(image), 0, 0)
        package[row + 12 : row + 20] = crc_words(image)
        package.extend(image)
        package.extend(bytes(align(len(package), MEMBER_ALIGNMENT) - len(package)))
    struct.pack_into(
        "<4s5I", package, 0, b"MSTR", len(members), DEVICE, 0, 0, len(package)
    )
    struct.pack_into("<I4s", package, header_size - 8, SHARED_BANKS, b"MEND")
    package[12:20] = crc_words(package[:header_size])
    package.extend(struct.pack("<I", zlib.crc32(package)))
    mstr(package, 0)
    return bytes(package)


def captured_bss(flash, offset):
    package = mstr(flash, offset)
    images = [
        image for image in package["images"] if int(image["core_magic"], 16) == BSS
    ]
    if len(images) != 1:
        raise ValueError("the reference package must contain one BSS member")
    (image,) = images
    start = offset + image["offset_in_package"]
    return flash[start : start + image["size"]]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mss-elf", type=Path, required=True)
    radio_input = parser.add_mutually_exclusive_group()
    radio_input.add_argument("--bss-rprc", type=Path)
    radio_input.add_argument(
        "--bss-from-flash", type=Path, help="Radar flash capture or vendor MSTR image"
    )
    parser.add_argument(
        "--bss-package-offset",
        type=lambda value: int(value, 0),
        help="MSTR offset in the input file",
    )
    parser.add_argument("--dss-elf", type=Path)
    parser.add_argument(
        "--output", type=Path, required=True, help="New output container"
    )
    args = parser.parse_args()
    if (args.bss_from_flash is None) != (args.bss_package_offset is None):
        parser.error("provide --bss-from-flash together with --bss-package-offset")
    if args.bss_package_offset is not None and args.bss_package_offset < 0:
        parser.error("--bss-package-offset must be nonnegative")
    has_bss = args.bss_rprc is not None or args.bss_from_flash is not None
    if has_bss != (args.dss_elf is not None):
        parser.error("provide a BSS input and --dss-elf for a multicore image")
    try:
        members = [(MSS, elf_to_rprc(args.mss_elf.read_bytes(), MSS))]
        if has_bss:
            if args.bss_rprc is not None:
                bss = args.bss_rprc.read_bytes()
            else:
                bss = captured_bss(
                    args.bss_from_flash.read_bytes(), args.bss_package_offset
                )
            members.extend(
                (
                    (BSS, bss),
                    (DSS, elf_to_rprc(args.dss_elf.read_bytes(), DSS)),
                )
            )
        image = pack_mstr(members)
        with args.output.open("xb") as output:
            output.write(image)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(f"Wrote {len(image)} bytes to {args.output}")


if __name__ == "__main__":
    main()
