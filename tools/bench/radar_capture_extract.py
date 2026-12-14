"""Validate bench NOR snapshots and export independent simulator recordings."""

import argparse
import json
import struct
import sys
import zlib
from pathlib import Path

import numpy as np

from sim.model import Waveform
from sim.native import Native
from sim.recording import (
    CAPTURE_KNOWN_FLAGS,
    capture_native_options,
    capture_flags_for_native,
)
from tools.release import inspect_radar_package
from tools.release.radar_layout import (
    CAPTURE_EXTENTS,
    CAPTURE_COMPACT_EXTENTS,
    capture_slots as slot_addresses,
)

MAGIC = 0x38504346
HEADER = 512
CUBE = 212 * 72 * 12 * 4
HISTORY = 212 * 12 * 8 * 4
CONDITIONED = 12 * 64 * 4
POINTS = 130 * 20
PAYLOAD = CUBE + HISTORY + CONDITIONED + POINTS
RECORD = HEADER + PAYLOAD
SLOT = (RECORD + 4095) & ~4095
FIELDS = (
    "magic version header_bytes record_bytes payload_crc32 header_crc32 frame_number reason "
    "cube_bytes history_bytes conditioned_bytes points_bytes ranges loops antennas history_frames "
    "oldest mode dynamic_count static_count index clock_ms waveform flags"
).split()


def waveform():
    # Format waveform 1 identifies these exact normal RF register fields. Do not
    # relabel a recording using a future checkout's possibly changed RF profile.
    return Waveform(
        0x58E38E38 * 2.7e9 / 2**26,
        1414 * 2.7e9 * 900 / 2**26 * 1e6,
        4364000.0,
        1400e-8,
        6600e-8,
        630e-8,
        0.1,
    ).metadata()


def phase_record(active):
    payload = active[4:100]
    crc = 65535
    for byte in payload:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    return payload + crc.to_bytes(2, "big")


def decode_header(raw):
    if len(raw) != HEADER:
        raise ValueError("truncated capture header")
    h = dict(zip(FIELDS, struct.unpack_from("<24I", raw), strict=True))
    if (h["magic"], h["version"], h["header_bytes"], h["record_bytes"]) != (
        MAGIC,
        1,
        HEADER,
        RECORD,
    ):
        raise ValueError("unsupported capture magic/version/lengths")
    checked = bytearray(raw)
    struct.pack_into("<I", checked, 20, 0)
    if zlib.crc32(checked) != h["header_crc32"]:
        raise ValueError("capture header CRC32 mismatch")
    if tuple(h[k] for k in FIELDS[8:16]) != (
        CUBE,
        HISTORY,
        CONDITIONED,
        POINTS,
        212,
        72,
        12,
        8,
    ):
        raise ValueError("unsupported capture dimensions or payload lengths")
    if (
        h["oldest"] >= 8
        or h["mode"] > 4
        or h["dynamic_count"] + h["static_count"] > 130
    ):
        raise ValueError("invalid capture state/counts")
    if (
        h["waveform"] != 1
        or h["flags"] & ~CAPTURE_KNOWN_FLAGS
        or h["reason"] not in (1, 2, 3, 4)
    ):
        raise ValueError("unsupported capture waveform/flags/reason")
    message = raw[220:356]
    op, address, dynamic, static, number = struct.unpack_from("<5I", message)
    if (op, dynamic, static, number) != (
        0xFEED0101,
        h["dynamic_count"],
        h["static_count"],
        h["frame_number"],
    ):
        raise ValueError("capture frame message disagrees with header")
    base = address - (number & 1) * POINTS
    if base % 4 or not 0x7E0000 <= base <= 0x820000 - 2 * POINTS:
        raise ValueError("capture point-bank address is outside DSS L2")
    event_frame, event_bits, flight_address, flight_bytes, flight_crc32 = (
        struct.unpack_from("<5I", raw, 454)
    )
    if h["flags"] & 16 or event_bits:
        h.update(
            event_frame=event_frame,
            event_bits=event_bits,
            flight_address=flight_address,
            flight_bytes=flight_bytes,
            flight_crc32=flight_crc32,
        )
    if h["flags"] & 32:
        h.update(
            blocking_raw=True,
            max_serviced_start_gap_ms=struct.unpack_from("<I", raw, 498)[0],
            acquisition_gap_ms=struct.unpack_from("<I", raw, 506)[0],
        )
    h.update(
        geometry_hex=raw[96:120].hex(),
        active_calibration_hex=raw[120:220].hex(),
        point_base=base,
        phase_record_hex=raw[356:454].hex() if h["flags"] & 1 else None,
    )
    return h


def records(image, start=None, end=None, *, allow_incomplete=False, errors=None):
    if len(image) != 0x800000 or (start is None) != (end is None):
        raise ValueError("requires an 8-MiB NOR dump and sector-aligned bounds")
    for address in slot_addresses(
        ((start, end),) if start is not None else CAPTURE_EXTENTS
    ):
        raw = image[address : address + HEADER]
        slot = image[address : address + SLOT]
        marker = struct.pack("<II", MAGIC, 1)
        if raw[:8] != marker and all((a & b) == b for a, b in zip(raw[:8], marker)):
            if slot != b"\xff" * SLOT:
                if allow_incomplete:
                    print(
                        f"incomplete uncommitted capture at {address:#x}; ignored",
                        file=sys.stderr,
                    )
                    continue
                raise ValueError(
                    f"uncommitted capture at {address:#x}; use --allow-incomplete to skip"
                )
            continue
        # A compact envelope may occupy the fourth raw slot.
        if struct.unpack_from("<I", raw)[0] == 0x31504D43:
            continue
        try:
            h = decode_header(raw)
            payload = image[address + HEADER : address + RECORD]
            if zlib.crc32(payload) != h["payload_crc32"]:
                raise ValueError(f"capture payload CRC32 mismatch at {address:#x}")
        except (ValueError, struct.error) as exc:
            if errors is None:
                raise
            errors.append(dict(address=address, error=str(exc)))
            continue

        yield address, h, raw, payload


def event_counters(image):
    latest = None
    valid = torn = 0
    histograms = {}
    diagnostics = []
    for at in range(0x511000, 0x540000, 64):
        raw = image[at : at + 64]
        if raw == b"\xff" * 64:
            break
        magic, version, address = struct.unpack_from("<3I", raw)
        crc = struct.unpack_from("<I", raw, 44)[0]
        checked = raw[:44] if version == 1 else raw[:44] + bytes(4) + raw[48:]
        if (
            magic == 0x31545645
            and version in (1, 2, 3)
            and address == at
            and zlib.crc32(checked) == crc
        ):
            latest = struct.unpack_from("<8I", raw, 12)
            valid += 1
            if version == 2:
                minute = struct.unpack_from("<I", raw, 48)[0]
                if minute != 0xFFFFFFFF:
                    histograms[(latest[0], minute)] = list(
                        struct.unpack_from("<6H", raw, 52)
                    )
            elif version == 3:
                cause, stage, uptime, frame = struct.unpack_from("<4I", raw, 48)
                diagnostics.append(
                    dict(
                        boot=latest[0],
                        reset_cause_raw=cause,
                        checkpoint_stage=stage,
                        uptime_ms=uptime,
                        frame=frame,
                        scope="Last committed checkpoint, not exact reset/crash instant",
                    )
                )
        else:
            torn += 1
    names = "boots track_births presence_rises zone_changes captures_taken skipped_full skipped_busy capture_failures".split()
    return dict(
        counters=dict(zip(names, latest)) if latest else None,
        committed_entries=valid,
        torn_entries=torn,
        minute_histograms=[
            dict(boot=b, minute=m, counts=v) for (b, m), v in histograms.items()
        ],
        boot_diagnostics=diagnostics,
        histogram_bins=["0", "1-3", "4-7", "8-15", "16-31", "32+"],
        scope="Last committed append-only totals; abrupt power loss can lose the in-progress entry/current minute",
    )


def audit_layout(image):
    from tools.release.pack_radar_release import BANKS, BANK_SIZE, JOURNAL

    if len(image) != 0x800000:
        raise ValueError("requires an 8-MiB NOR dump")
    gaps = []
    first = None
    for address in range(0, len(image) + 4096, 4096):
        erased = (
            address < len(image)
            and not JOURNAL <= address < BANKS["b"] + BANK_SIZE
            and image[address : address + 4096] == b"\xff" * 4096
        )
        if erased and first is None:
            first = address
        if not erased and first is not None:
            gaps.append(dict(start=first, end=address, bytes=address - first))
            first = None
    return dict(
        erased_sector_runs_outside_release_storage=gaps,
        total_erased_bytes=sum(g["bytes"] for g in gaps),
        record_bytes=RECORD,
        slot_bytes=SLOT,
        contiguous_slots=sum(g["bytes"] // SLOT for g in gaps),
        capture_extents=[
            dict(start=a, end=b, slots=(b - a) // SLOT) for a, b in CAPTURE_EXTENTS
        ],
        capture_slots=list(slot_addresses()),
        caveat="Capture-only reuse requires prepared flash, normal release A and full-flash restore.",
    )


def export_record(path, header, raw_header, payload, provenance):
    path.mkdir(parents=True, exist_ok=False)
    cursor = 0
    for name, count, dtype, shape in (
        ("frames", CUBE, "<i2", (1, 212, 72, 12, 2)),
        ("history", HISTORY, "<i2", (212, 12, 8, 2)),
        ("conditioned", CONDITIONED, "<i2", (12, 64, 2)),
        ("points", POINTS, "<f4", (130, 5)),
    ):
        array = np.frombuffer(payload[cursor : cursor + count], dtype=dtype).reshape(
            shape
        )
        np.save(path / (name + ".npy"), array, allow_pickle=False)
        cursor += count
    (path / "message.bin").write_bytes(raw_header[220:356])
    (path / "capture-header.bin").write_bytes(raw_header)
    meta = dict(
        version=2,
        kind="cube",
        history="snapshot",
        waveform=waveform(),
        calibration_hex=phase_record(
            bytes.fromhex(header["active_calibration_hex"])
        ).hex(),
        frame_numbers=[header["frame_number"]],
        capture=header,
        provenance=provenance,
    )
    (path / "manifest.json").write_text(json.dumps(meta, indent=2) + "\n")


def check_recording(path, native):
    from sim.recording import Recording

    record = Recording(path)
    h = record.meta["capture"]
    if native.capon_lags != bool(h["flags"] & 2):
        raise ValueError("replay Capon kernel differs from recorded flags")
    options = capture_native_options(h)
    if native.weak_static is None or bool(native.weak_static) != options["weak_static"]:
        raise ValueError(
            "replay weak_static preset differs from recorded flags (explicit selection required)"
        )
    capture_flags_for_native(native)
    native.restore_dss(
        record.history,
        record.conditioned,
        bytes.fromhex(h["geometry_hex"] + h["active_calibration_hex"]),
        h["oldest"],
    )
    actual, message = native.replay_dss(
        record.frames[0], record.numbers[0], h["mode"], h["point_base"]
    )
    wanted = np.load(Path(path) / "points.npy", allow_pickle=False)
    if wanted.shape != (130, 5) or wanted.dtype != np.dtype("<f4"):
        raise ValueError("bad recorded point bank shape/type")
    if actual.tobytes() != wanted.tobytes():
        a = actual.view("<u4").reshape(-1)
        b = wanted.view("<u4").reshape(-1)
        index = int(np.flatnonzero(a != b)[0])
        raise ValueError(
            f"DSS point mismatch: point {index // 5}, word {index % 5}: "
            f"host {int(a[index]):08x}, device {int(b[index]):08x}"
        )
    if message != (Path(path) / "message.bin").read_bytes():
        raise ValueError("DSS result message differs from device")
    return dict(
        frame=h["frame_number"],
        dynamic=h["dynamic_count"],
        static=h["static_count"],
        point_bytes=POINTS,
        message_bytes=136,
        identical=True,
        reference=record.meta["provenance"].get(
            "reference_points", "device-recorded points"
        ),
    )


COMPACT_MAGIC = 0x31504D43
COMPACT_EXTENTS = CAPTURE_COMPACT_EXTENTS


def compact_records(image, *, errors=None):
    for first, last in COMPACT_EXTENTS:
        for at in range(first, last - 0x20000 + 1, 0x20000):
            raw = image[at : at + HEADER]
            if struct.unpack_from("<I", raw)[0] != COMPACT_MAGIC:
                continue
            try:
                h = dict(zip(FIELDS, struct.unpack_from("<24I", raw), strict=True))
                checked = bytearray(raw)
                struct.pack_into("<I", checked, 20, 0)
                if (
                    h["version"] != 1
                    or h["header_bytes"] != HEADER
                    or not HEADER + 512 <= h["record_bytes"] <= 0x20000
                ):
                    raise ValueError(f"invalid compact lengths at {at:#x}")
                if zlib.crc32(checked) != h["header_crc32"]:
                    raise ValueError(f"compact header CRC mismatch at {at:#x}")
                keys = "event_frame event_bits flight_address flight_bytes flight_crc32".split()
                h.update(zip(keys, struct.unpack_from("<5I", raw, 454)))
                if struct.unpack_from("<I", raw, 494)[0] == 0x314D4954:
                    h.update(
                        max_serviced_start_gap_ms=struct.unpack_from("<I", raw, 498)[0],
                        max_delivery_gap_ms=struct.unpack_from("<I", raw, 506)[0],
                    )
                if (h["flight_address"], h["flight_bytes"]) != (
                    at + HEADER,
                    h["record_bytes"] - HEADER,
                ):
                    raise ValueError(f"compact flight extent mismatch at {at:#x}")
            except (ValueError, struct.error) as exc:
                if errors is None:
                    raise
                errors.append(dict(address=at, error=str(exc)))
                continue

            yield at, h, raw


def export_flight(path, image, h, *, verify):
    from sim.flight import replay as replay_mss, decode as decode_flight

    at, n = h["flight_address"], h["flight_bytes"]
    if not 512 <= n <= 0x20000:
        raise ValueError("invalid MSS flight length")
    flight = image[at : at + n]
    if zlib.crc32(flight) != h["flight_crc32"]:
        raise ValueError("MSS flight CRC mismatch")
    info = inspect_radar_package.mstr(image, 0x560000)["images"][0]
    start = 0x560000 + info["offset_in_package"]
    mss = image[start : start + info["size"]]
    (path / "mss-flight.bin").write_bytes(flight)
    (path / "mss.rprc").write_bytes(mss)
    meta, state, rows, model = decode_flight(flight)
    if meta["last_frame"] != h["frame_number"]:
        raise ValueError("MSS flight tail differs from captured frame")
    summary = [
        dict(
            frame=r["frame"],
            clock_ms=r["clock_ms"],
            dynamic=struct.unpack_from("<I", r["row"], 12)[0],
            static=struct.unpack_from("<I", r["row"], 16)[0],
            events=r["events"],
            tracks=len(r["tracks"]) // 24,
            presence=struct.unpack_from("<I", r["row"], 36)[0],
            zone_bits=struct.unpack_from("<I", r["row"], 40)[0],
            point_words=np.frombuffer(r["points"], dtype="<u4").reshape(-1, 5).tolist(),
            track_words=np.frombuffer(r["tracks"], dtype="<u4").reshape(-1, 6).tolist(),
        )
        for r in rows
    ]
    (path / "mss-frames.json").write_text(json.dumps(summary, indent=2) + "\n")
    result = replay_mss(flight, mss) if verify else dict(identical=None)
    (path / "mss-replay.json").write_text(json.dumps(result, indent=2) + "\n")
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("dump", type=Path)
    p.add_argument("--output", type=Path)
    p.add_argument("--start", type=lambda x: int(x, 0))
    p.add_argument("--end", type=lambda x: int(x, 0))
    p.add_argument("--audit-layout", action="store_true")
    p.add_argument("--allow-incomplete", action="store_true")
    p.add_argument(
        "--no-replay",
        action="store_true",
        help="Extract all evidence without claiming numerical verification",
    )
    p.add_argument("--dss-prefix")
    args = p.parse_args()
    native = None
    if args.dss_prefix is None:
        from tools.build.build import prefix

        args.dss_prefix = prefix("c6x")
    try:
        image = args.dump.read_bytes()
        if args.audit_layout:
            print(json.dumps(audit_layout(image), indent=2))
            return
        if args.output is None:
            p.error("extraction requires --output")
        if args.output.exists():
            raise ValueError("output directory already exists")
        args.output.mkdir(parents=True)
        (args.output / "event-counters.json").write_text(
            json.dumps(event_counters(image), indent=2) + "\n"
        )
        failures = []
        found = list(
            records(
                image,
                args.start,
                args.end,
                allow_incomplete=args.allow_incomplete,
                errors=failures,
            )
        )
        summary = [
            dict(
                record=f"slot-{e['address']:06x}", identical=False, errors=[e["error"]]
            )
            for e in failures
        ]
        native_options = None
        for address, h, header, payload in found:
            path = (
                args.output
                / f"capture-{h['index']:04d}-{address:06x}-frame-{h['frame_number']}"
            )
            export_record(
                path,
                h,
                header,
                payload,
                dict(source=str(args.dump), flash_offset=address),
            )
            result = dict(frame=h["frame_number"], identical=None, errors=[])
            package = inspect_radar_package.mstr(image, 0x560000)
            member = package["images"][2]
            off = 0x560000 + member["offset_in_package"]
            dss = image[off : off + member["size"]]
            (path / "dss.rprc").write_bytes(dss)
            if h["flags"] & 16:
                try:
                    index = list(slot_addresses()).index(address)
                    if h["flight_address"] != 0x770000 + index * 0x20000:
                        raise ValueError(
                            "MSS flight sidecar outside its assigned extent"
                        )
                    result["mss"] = export_flight(
                        path, image, h, verify=not args.no_replay
                    )
                except (ValueError, OSError, struct.error) as exc:
                    result["errors"].append("MSS: " + str(exc))
            if not args.no_replay:
                try:
                    options = capture_native_options(h)
                    if options != native_options:
                        if native:
                            native.close()
                        native = Native(**options)
                        native_options = options
                    try:
                        result.update(check_recording(path, native))
                        result["backend"] = "host-source"
                    except ValueError as exc:
                        from sim.ti_capture import replay as replay_ti

                        result["host_source_difference"] = str(exc)
                        result.update(replay_ti(path, dss, args.dss_prefix))
                        result["backend"] = "captured-ti-instructions"
                except (ValueError, OSError, struct.error) as exc:
                    result["identical"] = False
                    result["errors"].append("DSS: " + str(exc))
            (path / "verification.json").write_text(json.dumps(result, indent=2) + "\n")
            summary.append(dict(record=path.name, **result))
            print(f"{path}: " + json.dumps(result))
        # Compact records have no cube. They retain exact replayable MSS input
        # and checkpoint, with their own committed envelope and CRC.
        failures = []
        compact = list(compact_records(image, errors=failures))
        summary.extend(
            dict(
                record=f"compact-{e['address']:06x}",
                identical=False,
                errors=[e["error"]],
            )
            for e in failures
        )
        for address, h, header in compact:
            path = args.output / f"event-{address:06x}-frame-{h['frame_number']}"
            path.mkdir()
            (path / "capture-header.bin").write_bytes(header)
            (path / "manifest.json").write_text(
                json.dumps(dict(version=1, kind="mss-flight", capture=h), indent=2)
                + "\n"
            )
            result = dict(frame=h["frame_number"], identical=None, errors=[])
            try:
                result["mss"] = export_flight(path, image, h, verify=not args.no_replay)
                result["identical"] = result["mss"]["identical"]
            except (ValueError, OSError, struct.error) as exc:
                result["errors"].append("MSS: " + str(exc))
            (path / "verification.json").write_text(json.dumps(result, indent=2) + "\n")
            summary.append(dict(record=path.name, **result))
            print(f"{path}: " + json.dumps(result))
        (args.output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        if not summary:
            raise ValueError("no complete captures found")
        if any(r["errors"] for r in summary):
            p.exit(
                1,
                "All readable records extracted; per-record failures are in summary.json\n",
            )
    except (ValueError, OSError, struct.error) as exc:
        p.exit(1, f"{exc}\n")
    finally:
        if native:
            native.close()


if __name__ == "__main__":
    main()
