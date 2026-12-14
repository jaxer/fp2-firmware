"""Parse TI MSTR/RPRC packages: headers, CRC32 trailers, CRC64 fields and every RPRC section."""

import hashlib
import struct
import zlib

from tools.release.rprc import align, inspect as rprc
from tools.release.verify_ti_crc64 import crc64_ti


def mstr(data, start):
    if start + 24 > len(data):
        raise ValueError("truncated MSTR header")
    magic, count, device, crc_high, crc_low, size = struct.unpack_from(
        "<6I", data, start
    )
    if magic != 0x5254534D or not 1 <= count <= 8:
        raise ValueError("invalid MSTR header")
    header_size = 24 + count * 32 + 8
    if size < header_size or start + size + 4 > len(data):
        raise ValueError("invalid MSTR image extent")
    if data[start + header_size - 4 : start + header_size] != b"MEND":
        raise ValueError("missing MEND marker")
    # TI Image Creator Figure 2: the word before MEND is bank allocation,
    # with numeric bytes BSS | MSS TCMB | MSS TCMA | DSS/L3 (MSB first).
    shared_memory_allocation = struct.unpack_from("<I", data, start + header_size - 8)[
        0
    ]
    shared_memory_banks = {
        "BSS": (shared_memory_allocation >> 24) & 0xFF,
        "MSS_TCMB": (shared_memory_allocation >> 16) & 0xFF,
        "MSS_TCMA": (shared_memory_allocation >> 8) & 0xFF,
        "DSS_L3": shared_memory_allocation & 0xFF,
    }
    header = bytearray(data[start : start + header_size])
    header[12:20] = bytes(8)
    if crc64_ti(header) != (crc_high << 32) | crc_low:
        raise ValueError("MSTR header CRC64 mismatch")
    images, intervals = [], []
    for i in range(count):
        row = struct.unpack_from("<8I", data, start + 24 + 32 * i)
        present, core, offset, hi, lo, length, r0, r1 = row
        if offset < header_size or offset + length > size or offset % 8:
            raise ValueError("invalid MSTR sub-image bounds")
        intervals.append((offset, offset + length))
        parsed = rprc(data, start + offset, length)
        payload = data[start + offset : start + offset + length]
        if crc64_ti(payload) != (hi << 32) | lo:
            raise ValueError("MSTR sub-image CRC64 mismatch")
        images.append(
            {
                "present_field": present,
                "core_magic": f"0x{core:08x}",
                "offset_in_package": offset,
                "size": length,
                "crc64_field": f"{hi:08x}{lo:08x}",
                "crc64_verified": True,
                "reserved": [r0, r1],
                "sha256": hashlib.sha256(
                    data[start + offset : start + offset + length]
                ).hexdigest(),
                "rprc": parsed,
            }
        )
    for left, right in zip(sorted(intervals), sorted(intervals)[1:]):
        if left[1] > right[0]:
            raise ValueError("overlapping MSTR sub-images")
    computed = zlib.crc32(data[start : start + size])
    trailer = struct.unpack_from("<I", data, start + size)[0]
    if computed != trailer:
        raise ValueError("MSTR appended CRC32 mismatch")
    return {
        "offset_in_partition": start,
        "declared_size": size,
        "size_with_crc32": size + 4,
        "device_id": device,
        "header_size": header_size,
        "rprc_count": count,
        "shared_memory_allocation": shared_memory_allocation,
        "shared_memory_banks": shared_memory_banks,
        "header_crc64_field": f"{crc_high:08x}{crc_low:08x}",
        "header_crc64_verified": True,
        "appended_crc32": f"0x{trailer:08x}",
        "appended_crc32_valid": True,
        "sha256": hashlib.sha256(data[start : start + size + 4]).hexdigest(),
        "images": images,
    }


def rprc_elf(data, image, *, machine, elf_flags, runtime_sections=()):
    """Build ELF32 mappings; RWX flags are analysis assumptions, not observations."""
    sections = [*image["rprc"]["sections"], *runtime_sections]
    if any(s["load_address"] > 0xFFFFFFFF for s in sections):
        raise ValueError("ELF32 section address exceeds 32 bits")
    count = len(sections)
    blob = bytearray(52 + count * 32)
    mappings = []
    for section in sections:
        blob.extend(b"\0" * (align(len(blob), 16) - len(blob)))
        offset = len(blob)
        source = section["data_offset_in_partition"]
        blob.extend(data[source : source + section["size"]])
        mappings.append((offset, section["load_address"], section["size"]))
    names = bytearray(b"\0")
    name_offsets = []
    for i in range(count):
        name_offsets.append(len(names))
        names.extend(f".rprc{i}\0".encode())
    str_name = len(names)
    names.extend(b".shstrtab\0")
    str_offset = len(blob)
    blob.extend(names)
    blob.extend(b"\0" * (align(len(blob), 4) - len(blob)))
    shoff = len(blob)
    blob.extend(b"\0" * 40)
    for i, (offset, address, size) in enumerate(mappings):
        blob.extend(
            struct.pack(
                "<10I", name_offsets[i], 1, 7, address, offset, size, 0, 0, 4, 0
            )
        )
        struct.pack_into(
            "<8I", blob, 52 + i * 32, 1, offset, address, address, size, size, 7, 4
        )
    blob.extend(
        struct.pack("<10I", str_name, 3, 0, 0, str_offset, len(names), 0, 0, 1, 0)
    )
    ident = b"\x7fELF\x01\x01\x01" + b"\0" * 9
    struct.pack_into(
        "<16sHHIIIIIHHHHHH",
        blob,
        0,
        ident,
        2,
        machine,
        1,
        image["rprc"]["entrypoint"],
        52,
        shoff,
        elf_flags,
        52,
        32,
        count,
        40,
        count + 2,
        count + 1,
    )
    return bytes(blob)


def dss_l1p_copies(data, image):
    """Resolve uncompressed L1P records carried by the TI linker copy table."""
    sections = image["rprc"]["sections"]
    copies = []
    for section in sections:
        start = section["data_offset_in_partition"]
        size = section["size"]
        if size < 16:
            continue
        record_bytes, count = struct.unpack_from("<HH", data, start)
        if record_bytes != 12 or size != 4 + record_bytes * count:
            continue
        for offset in range(4, size, record_bytes):
            source, destination, length = struct.unpack_from(
                "<III", data, start + offset
            )
            if not (0x00E00000 <= destination < destination + length <= 0x00E08000):
                continue
            for loaded in sections:
                delta = source - loaded["load_address"]
                if 0 <= delta and delta + length <= loaded["size"]:
                    copies.append(
                        {
                            "load_address": destination,
                            "source_address": source,
                            "size": length,
                            "data_offset_in_partition": loaded[
                                "data_offset_in_partition"
                            ]
                            + delta,
                            "copy_table_address": section["load_address"],
                        }
                    )
                    break
    for copy in copies:
        first = copy["load_address"]
        end = first + copy["size"]
        if any(
            other is not copy
            and other["load_address"] < end
            and first < other["load_address"] + other["size"]
            for other in [*sections, *copies]
        ):
            raise ValueError(f"Overlapping DSS runtime copy at {first:#x}")
    return copies


def dss_elf(data, image):
    return rprc_elf(
        data,
        image,
        machine=140,
        elf_flags=0,
        runtime_sections=dss_l1p_copies(data, image),
    )
