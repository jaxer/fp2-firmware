#!/usr/bin/env python3
"""Supported vendor radar layout and identity; no device access."""

from __future__ import annotations

import hashlib
import struct
from tools.release.verify_ti_crc64 import crc64_ti

SUPPORTED_BUNDLE_SHA256 = (
    "d2ebea24b9e52014d50541a6e83646211b19f296f2381fdc9fb586c342a1dcb1"
)


def validate_source(source):
    if len(source) != 0x1000000:
        raise ValueError("Requires an owner-supplied 16MiB ESP32 backup")
    bundle = source[0x433000 : 0x433000 + 0x250011]
    if hashlib.sha256(bundle).hexdigest() != SUPPORTED_BUNDLE_SHA256:
        raise ValueError(
            "Unsupported vendor radar bundle; do not bypass the identity check"
        )


PARTITION_OFFSET = 0x433000
PARTITION_SIZE = 0x400000
PACKAGE_OFFSETS = (0, 0x12000, 0xC0000, 0xD2000, 0x1A0000)
PATCHES = (
    (0x2652E, bytes.fromhex("4a7e"), bytes.fromhex("6522")),
    (0x26534, bytes.fromhex("497e"), bytes.fromhex("6521")),
)
GETTER = bytes.fromhex(
    "0f491cb50968044607a04a7e8df80020497efef797fc4ff48171204600226b46f2f748fd1cbd"
)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def crc_words(data):
    value = crc64_ti(data)
    return struct.pack("<II", value >> 32, value & 0xFFFFFFFF)


# Normal-only bench capture allocation order; end-exclusive, sector aligned.
# Includes dormant factory fall/model/sleep and the first erased tail gap.
# Never includes either loader, factory normal package, selector/settings, A,
# journal, or the OTA marker sector. Match radar_capture_store.h (host test).
CAPTURE_EXTENTS = (
    (0x6A0000, 0x7F0000),
    (0x392000, 0x510000),
    (0x100000, 0x2C0000),
    (0x511000, 0x540000),
    (0x7F0000, 0x800000),
)

CAPTURE_RECORD_BYTES = (
    512 + 212 * 72 * 12 * 4 + 212 * 12 * 8 * 4 + 12 * 64 * 4 + 130 * 20
)
CAPTURE_SLOT_BYTES = (CAPTURE_RECORD_BYTES + 4095) & ~4095


def capture_slots(extents=CAPTURE_EXTENTS):
    for start, end in extents:
        if start % 4096 or end % 4096 or not 0 <= start < end <= 0x800000:
            raise ValueError("requires sector-aligned bounds within 8-MiB NOR")
        yield from range(start, end - CAPTURE_SLOT_BYTES + 1, CAPTURE_SLOT_BYTES)


# New capture sessions: three priority raw cubes and thirteen exact MSS windows.
CAPTURE_RAW_EXTENTS = ((0x6A0000, 0x769000), (0x392000, 0x45B000), (0x100000, 0x1C9000))
CAPTURE_COMPACT_EXTENTS = (
    (0x1C9000, 0x2B0000),
    (0x45B000, 0x4FB000),
    (0x7D0000, 0x7F0000),
)
CAPTURE_COMPACT_SLOT = 0x20000


def compact_slots():
    for first, last in CAPTURE_COMPACT_EXTENTS:
        yield from range(first, last - CAPTURE_COMPACT_SLOT + 1, CAPTURE_COMPACT_SLOT)
