#!/usr/bin/env python3
"""Build an offline FP2 update bundle with source-built applications."""

from pathlib import Path

import argparse
import os

from tools.release.inspect_radar_bundle import (
    MARKER_OFFSET,
    envelope_candidate,
    inspect,
)
from tools.release.inspect_radar_package import mstr
from tools.release.pack_radar_image import BSS, DSS, MSS
from tools.release.radar_layout import (
    PACKAGE_OFFSETS,
    PARTITION_OFFSET,
    PARTITION_SIZE,
    SUPPORTED_BUNDLE_SHA256,
    validate_source,
)

# Flash 0x440000–0x460000 holds the model record loaded by the fall application.
FALL_MODEL_OFFSET = 0x180000
PUBLIC_VENDOR_BUNDLE_SHA256 = (
    "964d1fc24a78b1dcb1b8c18e3b4167ef475bb4b7cb87c68485909407ba31d2c2"
)


def replace_application(original, overlay, offset, limit, old, candidate, name):
    replacement = mstr(candidate, 0)
    if replacement["size_with_crc32"] != len(candidate):
        raise ValueError("the candidate must contain exactly one complete MSTR package")
    if [int(image["core_magic"], 16) for image in replacement["images"]] != [
        MSS,
        BSS,
        DSS,
    ]:
        raise ValueError(
            f"the {name} application requires MSS, BSS and DSS in boot order"
        )
    for field in ("device_id", "shared_memory_allocation"):
        if replacement[field] != old[field]:
            raise ValueError(f"{name} application changed {field}")
    if replacement["images"][1]["sha256"] != old["images"][1]["sha256"]:
        raise ValueError("BSS must match the one in the original update bundle")
    if offset + len(candidate) > limit:
        raise ValueError(f"{name} candidate exceeds its application slot")
    if offset + old["size_with_crc32"] > limit or any(
        original[offset + old["size_with_crc32"] : limit]
    ):
        raise ValueError(f"unexpected data at the end of the {name} application slot")
    overlay[offset:limit] = candidate.ljust(limit - offset, b"\0")
    return replacement["sha256"]


def stage(backup, candidate=None, fall_candidate=None, sleep_candidate=None):
    validate_source(backup)
    original = backup[PARTITION_OFFSET : PARTITION_OFFSET + PARTITION_SIZE]
    return replace_applications(original, candidate, fall_candidate, sleep_candidate)


def replace_applications(original, candidate, fall_candidate, sleep_candidate):
    if candidate is None and fall_candidate is None and sleep_candidate is None:
        raise ValueError("provide a normal, fall or sleep application")
    _, normal, next_package, fall, sleep = PACKAGE_OFFSETS
    layouts = {offset: mstr(original, offset)["sha256"] for offset in PACKAGE_OFFSETS}
    overlay = bytearray(original)
    for offset, limit, image, name in (
        (normal, next_package, candidate, "normal"),
        (fall, FALL_MODEL_OFFSET, fall_candidate, "fall"),
        (sleep, MARKER_OFFSET, sleep_candidate, "sleep"),
    ):
        if image is not None:
            layouts[offset] = replace_application(
                original, overlay, offset, limit, mstr(original, offset), image, name
            )
    bundle = envelope_candidate(original, overlay)
    if bundle[FALL_MODEL_OFFSET:sleep] != original[FALL_MODEL_OFFSET:sleep]:
        raise ValueError("the fall model record changed")
    for offset, digest in layouts.items():
        if mstr(bundle, offset)["sha256"] != digest:
            raise ValueError(f"unexpected staged package at {offset:#x}")
    return bundle


def validate_application_bundle(backup, bundle):
    """Require the received file to reproduce an overlay of the three application slots."""
    envelope = inspect(bundle)
    if envelope["size"] != len(bundle):
        raise ValueError("the application bundle contains data beyond its envelope")
    applications = []
    for offset in (PACKAGE_OFFSETS[1], *PACKAGE_OFFSETS[3:]):
        size = mstr(bundle, offset)["size_with_crc32"]
        applications.append(bundle[offset : offset + size])
    if stage(backup, *applications) != bundle:
        raise ValueError("the bundle changed bytes outside the three application slots")
    return envelope


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument(
        "--esp32-backup", type=Path, help="Owner's original ESP32 backup"
    )
    source.add_argument(
        "--vendor-bundle",
        type=Path,
        help="Verified standalone vendor FP2 radar OTA bundle",
    )
    parser.add_argument("--application", type=Path, help="New normal-mode MSTR package")
    parser.add_argument(
        "--fall-application", type=Path, help="New fall-mode MSTR package"
    )
    parser.add_argument(
        "--sleep-application", type=Path, help="New sleep-mode MSTR package"
    )
    parser.add_argument(
        "--output", type=Path, required=True, help="New private output file"
    )
    args = parser.parse_args()
    try:
        normal = args.application.read_bytes() if args.application else None
        fall = args.fall_application.read_bytes() if args.fall_application else None
        sleep = args.sleep_application.read_bytes() if args.sleep_application else None
        if args.esp32_backup:
            bundle = stage(args.esp32_backup.read_bytes(), normal, fall, sleep)
        else:
            original = args.vendor_bundle.read_bytes()
            envelope = inspect(original)
            if envelope["size"] != len(original) or envelope["sha256"] not in (
                SUPPORTED_BUNDLE_SHA256,
                PUBLIC_VENDOR_BUNDLE_SHA256,
            ):
                raise ValueError("unsupported standalone vendor FP2 radar OTA bundle")
            bundle = replace_applications(original, normal, fall, sleep)
        with open(args.output, "xb", opener=private_file) as output:
            output.write(bundle)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(
        f"Wrote {len(bundle)} bytes to {args.output}. SHA-256 {inspect(bundle)['sha256']}"
    )


def private_file(path, flags):
    return os.open(path, flags, 0o600)


if __name__ == "__main__":
    main()
