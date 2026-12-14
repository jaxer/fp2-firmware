"""Prepare a private bench NOR image offline; never accesses a device."""

import argparse
import ctypes as C
import json
import os
import struct
import subprocess
import tempfile
from pathlib import Path

from tools.build.source_paths import FirmwareSources
from tools.release.inspect_radar_package import mstr
from tools.release.pack_radar_image import MSS, BSS, DSS
from tools.release.pack_radar_release import BANKS, JOURNAL, MAGIC, RECORD_SIZE
from tools.release.radar_layout import (
    CAPTURE_SLOT_BYTES as SLOT,
    capture_slots as slot_addresses,
    CAPTURE_RAW_EXTENTS,
    CAPTURE_COMPACT_EXTENTS,
    compact_slots,
)

ReadFlash = C.CFUNCTYPE(C.c_bool, C.c_void_p, C.c_uint32, C.c_void_p, C.c_size_t)


class Section(C.Structure):
    _fields_ = [
        (name, C.c_uint32) for name in ("flash_offset", "load_address", "copy_size")
    ]


class Plan(C.Structure):
    _fields_ = [
        ("package_offset", C.c_uint32),
        ("mss_entry", C.c_uint32),
        ("section_count", C.c_size_t),
        ("sections", Section * 64),
        ("generation", C.c_uint32),
    ]


ROOT = Path(__file__).resolve().parents[2]
Attempt = C.CFUNCTYPE(C.c_bool, C.c_void_p, C.c_uint32)


def boot_plan(image):
    """Run the actual source planner, including all package CRC64 checks."""
    flash = bytearray(image)
    reads, programs = [], []

    @ReadFlash
    def read(_, address, output, size):
        if address + size > len(flash):
            return False
        reads.append((address, size))
        C.memmove(output, bytes(flash[address : address + size]), size)
        return True

    @Attempt
    def attempt(_, address):
        if not JOURNAL <= address <= BANKS["a"] - 8 or (address - JOURNAL) % 32 != 16:
            return False
        if flash[address : address + 8] != b"\xff" * 8:
            return False
        flash[address : address + 8] = bytes(8)
        programs.append(address)
        return True

    with tempfile.TemporaryDirectory(prefix="radar-capture-boot-") as temporary:
        library = Path(temporary) / "boot.so"
        subprocess.run(
            [
                "cc",
                "-std=c11",
                "-O2",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-pedantic",
                "-shared",
                "-fPIC",
                str(ROOT / "loader/core/stage.c"),
                str(ROOT / "loader/core/release.c"),
                "-o",
                str(library),
                *FirmwareSources().include_flags(),
            ],
            check=True,
            timeout=30,
        )
        code = C.CDLL(str(library)).fp2_radar_plan_recoverable_boot
        code.argtypes = [ReadFlash, Attempt, C.c_void_p, C.POINTER(Plan)]
        code.restype = C.c_bool
        plan = Plan()
        if not code(read, attempt, None, C.byref(plan)):
            raise ValueError("loader rejected the image")
    return plan, reads, programs


def boot_check(image):
    plan, reads, programs = boot_plan(image)
    if plan.package_offset != 0x560000 or not plan.generation:
        raise ValueError("prepared image does not select normal release A")
    # B's 16-byte header is inspected to discard B. No payload, fall/sleep,
    # model or whole-bundle checksum may be read from reclaimed storage.
    from tools.release.radar_layout import CAPTURE_EXTENTS

    for address, size in reads:
        if (address, size) != (BANKS["b"], 16) and any(
            address < end and start < address + size for start, end in CAPTURE_EXTENTS
        ):
            raise ValueError(f"normal boot read reclaimed storage at {address:#x}")
    for section in plan.sections[: plan.section_count]:
        if (
            not 0x560000
            <= section.flash_offset
            < section.flash_offset + section.copy_size
            <= 0x5D0000
        ):
            raise ValueError("normal boot section is outside protected A normal slot")
    return dict(
        generation=plan.generation,
        normal=plan.package_offset,
        boot_reads=len(reads),
        trial_programs=programs,
    )


def prepare(original, stage, application=None):
    if len(original) != 0x800000:
        raise ValueError(
            "requires an 8-MiB known-good NOR dump with the source stage installed"
        )
    info = mstr(stage, 0)
    installed = mstr(original, 0x2C0000)
    if (
        info["size_with_crc32"] != len(stage)
        or len(stage) > 0x12000
        or [int(i["core_magic"], 16) for i in info["images"]] != [MSS]
        or info["sha256"] != installed["sha256"]
    ):
        raise ValueError(
            "--stage must match the installed source-stage MSTR at 0x2c0000"
        )
    selector = original[0x30000:0x30010]
    if (
        selector[0] != 0xAA
        or selector[15] != 0x55
        or selector[4] == 1
        or selector[2] in (8, 9)
    ):
        raise ValueError(
            "requires the existing normal-mode selector; it will not be modified"
        )
    image = bytearray(original)
    allowed = []
    if application is not None:
        app = mstr(application, 0)
        if (
            app["size_with_crc32"] != len(application)
            or len(application) > 0x70000
            or (app["device_id"], app["shared_memory_allocation"]) != (55, 6)
            or [int(i["core_magic"], 16) for i in app["images"]] != [MSS, BSS, DSS]
        ):
            raise ValueError(
                "capture application must be one normal MSS/BSS/DSS MSTR fitting release A"
            )
        old_bss = mstr(original, 0x2D2000)["images"][1]["sha256"]
        if app["images"][1]["sha256"] != old_bss:
            raise ValueError("capture BSS differs from the retained normal application")
        # Never recycle the journal. Choose a generation newer than all used
        # records and either bank header, then arm a single normal bench trial.
        used = [
            i + 1
            for i in range(2048)
            if original[JOURNAL + i * 32 : JOURNAL + (i + 1) * 32] != b"\xff" * 32
        ]
        for bank in BANKS.values():
            magic, generation, inverse, footer = struct.unpack_from(
                "<4I", original, bank
            )
            if magic == footer == MAGIC and inverse == generation ^ 0xFFFFFFFF:
                used.append(generation)
        generation = max(used, default=0) + 1
        if generation > 2048:
            raise ValueError(
                "release journal exhausted; never recycled by capture preparation"
            )
        record = JOURNAL + (generation - 1) * RECORD_SIZE
        image[record : record + 16] = struct.pack("<4I", 0, 0xFFFFFFFF, 0, 0)
        image[0x550000:0x550010] = struct.pack(
            "<4I", MAGIC, generation, generation ^ 0xFFFFFFFF, MAGIC
        )
        image[0x560000:0x5D0000] = application.ljust(0x70000, b"\xff")
        allowed += [(record, record + 16), (0x550000, 0x550010), (0x560000, 0x5D0000)]
    for address in slot_addresses():
        image[address : address + SLOT] = b"\xff" * SLOT
        allowed.append((address, address + SLOT))
    # Capture-only MSS flight sidecars and append-only event counters. Keep all
    # source-loader/journal/settings bytes outside these explicit extents.
    for start, end in (
        (0x770000, 0x7F0000),
        (0x511000, 0x540000),
        *CAPTURE_COMPACT_EXTENTS,
    ):
        image[start:end] = b"\xff" * (end - start)
        allowed.append((start, end))
    # Assert byte preservation outside the explicitly bounded mutations.
    cursor = 0
    for start, end in sorted(allowed):
        if image[cursor:start] != original[cursor:start]:
            raise ValueError("unexpected change outside capture allocation")
        cursor = max(cursor, end)
    if image[cursor:] != original[cursor:]:
        raise ValueError("unexpected change outside capture allocation")
    report = boot_check(image)
    report.update(
        slots=list(slot_addresses(CAPTURE_RAW_EXTENTS)),
        slot_bytes=SLOT,
        compact_slots=list(compact_slots()),
        compact_slot_bytes=0x20000,
        full_flash_restore_required=True,
    )
    return bytes(image), report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "dump", type=Path, help="known-good full flash with the source stage installed"
    )
    parser.add_argument(
        "--stage", type=Path, required=True, help="source-built loader stage MSTR"
    )
    parser.add_argument(
        "--application",
        type=Path,
        help="install this capture normal MSTR in A and arm a fresh trial",
    )
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    try:
        image, report = prepare(
            args.dump.read_bytes(),
            args.stage.read_bytes(),
            args.application.read_bytes() if args.application else None,
        )
        with open(
            args.output, "xb", opener=lambda path, flags: os.open(path, flags, 0o600)
        ) as output:
            output.write(image)
    except (ValueError, OSError) as exc:
        parser.exit(1, f"{exc}\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
