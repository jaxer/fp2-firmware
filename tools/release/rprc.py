"""Bounded RPRC section codec; address/architecture policy belongs to callers."""

import hashlib
import struct


def align(value, boundary=8):
    return (value + boundary - 1) & -boundary


def inspect(data, start, length):
    limit = start + length
    if length < 24 or limit > len(data):
        raise ValueError("invalid RPRC extent")
    magic, entry, reserved, count, version = struct.unpack_from("<5I", data, start)
    if magic != 0x43525052 or not 1 <= count <= 128:
        raise ValueError("invalid RPRC header")
    cursor, sections = start + 24, []
    for _ in range(count):
        if cursor + 24 > limit:
            raise ValueError("RPRC section header out of bounds")
        address, size, r0, r1, r2 = struct.unpack_from("<Q4I", data, cursor)
        content_start, content_end = cursor + 24, cursor + 24 + size
        if content_end > limit:
            raise ValueError("RPRC section content out of bounds")
        content = data[content_start:content_end]
        sections.append(
            {
                "header_offset_in_partition": cursor,
                "data_offset_in_partition": content_start,
                "load_address": address,
                "size": size,
                "reserved": [r0, r1, r2],
                "sha256": hashlib.sha256(content).hexdigest(),
            }
        )
        cursor = align(content_end)
    if cursor != limit:
        raise ValueError(
            f"RPRC parsed end {cursor:#x} differs from declared end {limit:#x}"
        )
    return {
        "entrypoint": entry,
        "version_field": version,
        "reserved": reserved,
        "sections": sections,
    }


def sections(data):
    """Return validated metadata and ordered (load address, bytes) pairs."""
    info = inspect(data, 0, len(data))
    loads = [
        (
            row["load_address"],
            data[
                row["data_offset_in_partition"] : row["data_offset_in_partition"]
                + row["size"]
            ],
        )
        for row in info["sections"]
    ]
    return info, loads
