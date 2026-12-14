"""Replay the *captured application* C674x code, with no DSP kernel substitutes.

The capture header carries replay seam addresses for future builds. The one
pre-seam field image below is accepted only by its complete RPRC SHA-256.
Unsupported instructions, unknown layouts and unmapped accesses fail closed.
"""

import hashlib
from pathlib import Path
import struct
import tempfile
import time

import numpy as np

KNOWN_SEAMS = {
    "29aecc80adf9364f9195e6509a235565649c9eab9292fb818b58f0942418579c": (
        0x81D0E0,
        0x819800,
        0x81ABE0,
        208136,
    )
}
SEAM_MAGIC = 0x31524954  # TIR1


def replay(recording, rprc, prefix="tic6x-none-elf-"):
    from tools.release.inspect_radar_package import rprc as parse, dss_elf
    from sim.emulation.c674x import NativeReplay, read_c674x_packets
    from .recording import Recording

    record = Recording(recording)
    header = (Path(recording) / "capture-header.bin").read_bytes()
    seam = struct.unpack_from("<5I", header, 474)
    if seam[0] == SEAM_MAGIC:
        init, process, after, conditioned_offset = seam[1:]
    else:
        digest = hashlib.sha256(rprc).hexdigest()
        if digest not in KNOWN_SEAMS:
            raise ValueError(f"No TI replay seam for captured DSS RPRC {digest}")
        init, process, after, conditioned_offset = KNOWN_SEAMS[digest]
    if not all(0x7E0000 <= pc < 0x820000 for pc in (init, process, after)):
        raise ValueError("TI replay seam outside L2")
    info = dict(rprc=parse(rprc, 0, len(rprc)))
    packets = {}
    with tempfile.TemporaryDirectory(prefix="captured-ti-") as tmp:
        elf = Path(tmp) / "dss.elf"
        elf.write_bytes(dss_elf(rprc, info))
        for section in info["rprc"]["sections"]:
            a, n = section["load_address"], section["size"]
            if 0x7E0000 <= a < a + n <= 0x820000:
                packets.update(read_c674x_packets(prefix, elf, a, a + n))
    dsp = NativeReplay(packets, table_seeds=True)
    try:
        for a, n in (
            (0x7E0000, 0x40000),
            (0x20000000, 0xC0000),
            (0x21080000, 0x8000),
            (0x30000000, 0x20000),
            (0x3FF00000, 0x20000),
        ):
            dsp.map_zero(a, n)
        for section in info["rprc"]["sections"]:
            a, n, off = (
                section[k] for k in ("load_address", "size", "data_offset_in_partition")
            )
            dsp.write(a, rprc[off : off + n])
        ws, ant, result, stop = 0x30000000, 0x30001000, 0x30002000, 0x3FF00000
        dsp.R.update(a4=ws, b3=stop, b15=0x3FF10000, b14=0x7E0200)
        dsp.run(init, stop)
        if not dsp.R["a4"]:
            raise ValueError("Captured TI workspace init failed")
        w = dsp.read(ws, 60)
        cube = struct.unpack_from("<I", w)[0]
        scratch = struct.unpack_from("<I", w, 56)[0]
        bank0, bank1 = struct.unpack_from("<2I", w, 16)
        split = struct.unpack_from("<H", w, 54)[0]
        h = record.meta["capture"]
        dsp.write(cube, record.frames[0].tobytes())
        dsp.write(bank0, record.history[:split].tobytes())
        dsp.write(bank1, record.history[split:].tobytes())
        dsp.write(ws + 52, bytes([h["oldest"]]))
        dsp.write(scratch + conditioned_offset, record.conditioned.tobytes())
        dsp.write(ant, bytes.fromhex(h["geometry_hex"] + h["active_calibration_hex"]))
        dsp.R.update(
            a4=ws,
            b4=ant,
            a6=h["mode"],
            b6=h["frame_number"],
            a8=h["point_base"],
            b8=result,
            b3=stop,
            b15=0x3FF10000,
            b14=0x7E0200,
        )
        began = time.monotonic()
        # Capture transport is the only substituted function: no hardware exists
        # in this host process. It cannot alter the already-produced point list.
        dsp.run(process, stop, {after: lambda cpu: cpu.R["b3"]})
        seconds = time.monotonic() - began
        if not dsp.R["a4"]:
            raise ValueError("Captured TI frame processing failed")
        descriptor = struct.unpack("<4I", dsp.read(result, 16))
        if descriptor != (
            h["point_base"] + (h["frame_number"] & 1) * 2600,
            h["dynamic_count"],
            h["static_count"],
            h["frame_number"],
        ):
            raise ValueError(f"Captured TI result descriptor differs: {descriptor}")
        points = (
            np.frombuffer(dsp.read(descriptor[0], 2600), "<f4").reshape(130, 5).copy()
        )
        wanted = np.load(Path(recording) / "points.npy", allow_pickle=False)
        different = np.argwhere(points.view("<u4") != wanted.view("<u4"))
        if len(different):
            i, j = map(int, different[0])
            raise ValueError(
                f"TI instruction replay differs: {len(different)} words; "
                f"point {i} word {j}: {points.view('<u4')[i, j]:08x} != {wanted.view('<u4')[i, j]:08x}"
            )
        message = struct.pack("<5I116x", 0xFEED0101, *descriptor)
        if message != (Path(recording) / "message.bin").read_bytes():
            raise ValueError("Captured TI result message differs from device")
        return dict(
            identical=True,
            frame=h["frame_number"],
            seconds=seconds,
            point_bytes=2600,
            message_bytes=136,
            dss_rprc_sha256=hashlib.sha256(rprc).hexdigest(),
            scope="Captured TI application instructions, all DSP stages; capture I/O skipped",
            interpreter=dsp.source_fingerprint,
        )
    finally:
        dsp.close()
