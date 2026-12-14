"""Isolated NOR model: simulated cube -> C append writer -> extractor -> DSS."""

from pathlib import Path
from tools.build.source_paths import FirmwareSources

import ctypes as C
import struct
import subprocess
import tempfile
import unittest
import zlib
from types import SimpleNamespace

import numpy as np

from sim.model import Effects, Scatterer, Simulator
from sim.native import Native
from sim.recording import capture_native_options, capture_flags_for_native
from tools.bench import radar_capture_extract as capture

ROOT = Path(__file__).resolve().parents[2]
READ = C.CFUNCTYPE(C.c_bool, C.c_void_p, C.c_uint32, C.c_void_p, C.c_size_t)
PROGRAM = C.CFUNCTYPE(C.c_bool, C.c_void_p, C.c_uint32, C.c_void_p)


class BootDiagnosticTests(unittest.TestCase):
    def test_writer_reader_prior_boot_and_histogram_roundtrip(self):
        with tempfile.TemporaryDirectory(prefix="capture-boot-diagnostic-") as name:
            directory = Path(name)
            exe = directory / "diagnostic"
            dump = directory / "isolated.bin"
            last = directory / "last-slot.bin"
            fw = FirmwareSources(ROOT)
            subprocess.run(
                [
                    "cc",
                    "-std=c11",
                    "-O2",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-pedantic",
                    "-DFP2_RADAR_CAPTURE",
                    *fw.include_flags(),
                    "-I" + str(ROOT / "esp32/components/fp2"),
                    "-I" + str(ROOT / "tests/radar/platform"),
                    str(ROOT / "tests/radar/platform/capture_boot_diagnostics.c"),
                    str(fw / "radar_capture_store.c"),
                    str(ROOT / "loader/core/release.c"),
                    "-o",
                    str(exe),
                ],
                check=True,
            )
            subprocess.run([exe, dump, last], check=True)
            tail = capture.event_counters(last.read_bytes())
            self.assertEqual(tail["counters"]["boots"], 4)
            self.assertEqual(tail["counters"]["track_births"], 17)
            self.assertEqual(tail["boot_diagnostics"], [])
            parsed = capture.event_counters(dump.read_bytes())
            self.assertEqual(parsed["counters"]["boots"], 8)
            self.assertEqual(parsed["counters"]["track_births"], 10)
            self.assertEqual(parsed["committed_entries"], 5)
            self.assertEqual(parsed["torn_entries"], 1)
            self.assertEqual(
                parsed["minute_histograms"],
                [dict(boot=7, minute=2, counts=[500, 40, 30, 20, 9, 1])],
            )
            self.assertEqual(
                [
                    (
                        r["boot"],
                        r["reset_cause_raw"],
                        r["checkpoint_stage"],
                        r["uptime_ms"],
                        r["frame"],
                    )
                    for r in parsed["boot_diagnostics"]
                ],
                [(7, 5, 3, 123456, 1234), (8, 0xF00D, 1, 0, 0)],
            )

    def test_empty_history_does_not_invent_a_reset_reason(self):
        parsed = capture.event_counters(b"\xff" * 0x800000)
        self.assertIsNone(parsed["counters"])
        self.assertEqual(parsed["boot_diagnostics"], [])
        self.assertEqual(parsed["minute_histograms"], [])


class Extent(C.Structure):
    _fields_ = [("start", C.c_uint32), ("end", C.c_uint32)]


class Port(C.Structure):
    _fields_ = [
        ("flash", READ),
        ("dss", READ),
        ("program", PROGRAM),
        ("context", C.c_void_p),
    ]


class CaptureTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix="radar-capture-test-")
        cls.directory = Path(cls.temp.name)
        library = cls.directory / "store.so"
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
                "-DFP2_RADAR_CAPTURE",
                *FirmwareSources().include_flags(),
                "radar/platform/iwr6843/common/radar_capture_store.c",
                "-o",
                str(library),
            ],
            cwd=ROOT,
            check=True,
        )
        cls.code = C.CDLL(str(library))
        cls.code.fp2_capture_store_begin.argtypes = [
            C.c_void_p,
            Port,
            C.POINTER(Extent),
            C.c_size_t,
            C.c_void_p,
            C.c_uint32,
        ]
        cls.code.fp2_capture_store_begin.restype = C.c_bool
        cls.code.fp2_capture_store_poll.argtypes = [C.c_void_p, Port]
        cls.code.fp2_capture_store_poll.restype = C.c_uint
        cls.code.fp2_capture_store_has_next.argtypes = [C.c_void_p]
        cls.code.fp2_capture_store_has_next.restype = C.c_bool
        cls.native = Native(capon_lags=False, weak_static=True)
        sim = Simulator(cls.native, 6843, Effects(multipath=False))
        for i in range(9):
            cls.native.frame(cls.native.range(sim.adc([])), i)
        history, conditioned, antenna, oldest = cls.native.dss_state()
        cube = cls.native.range(
            sim.adc([Scatterer(np.array([0.0, 3.0, 0.0]), np.array([0.0, 0.4, 0.0]))])
        )
        points, message = cls.native.replay_dss(cube, 9, 2, 0x7E1000)
        _, _, dynamic, static, _ = struct.unpack_from("<5I", message)
        assert dynamic > 0 and oldest != 0 and np.any(history)
        words = [
            capture.MAGIC,
            1,
            capture.HEADER,
            capture.RECORD,
            0,
            0,
            9,
            2,
            capture.CUBE,
            capture.HISTORY,
            capture.CONDITIONED,
            capture.POINTS,
            212,
            72,
            12,
            8,
            oldest,
            2,
            dynamic,
            static,
            0,
            0,
            1,
            capture_flags_for_native(cls.native, phase_record=True),
        ]
        header = bytearray(capture.HEADER)
        struct.pack_into("<24I", header, 0, *words)
        header[96:220] = antenna
        header[220:356] = message
        header[356:454] = capture.phase_record(antenna[24:])
        cls.snapshot = (
            bytes(header) + history.tobytes() + conditioned.tobytes() + points.tobytes()
        )
        cls.cube = cube.tobytes()

    @classmethod
    def tearDownClass(cls):
        cls.native.close()
        cls.temp.cleanup()

    def setUp(self):
        # These addresses belong to an isolated synthetic NOR, never a device.
        self.start, self.end = 0x600000, 0x800000
        self.image = bytearray(b"\xff" * 0x800000)
        self.snapshot = type(self).snapshot
        self.extents = None
        self.writes = []
        self.callback_errors = []

        def flash(_, address, output, size):
            if not self.allowed(address, size):
                self.callback_errors.append(("read", address, size))
                return False
            C.memmove(output, bytes(self.image[address : address + size]), size)
            return True

        def dss(_, address, output, size):
            for base, data in ((0x20000000, self.cube), (0x7E4000, self.snapshot)):
                if base <= address <= base + len(data) - size:
                    C.memmove(
                        output, data[address - base : address - base + size], size
                    )
                    return True
            self.callback_errors.append(("dss", address, size))
            return False

        def program(_, address, pointer):
            if not self.allowed(address, 8) or address % 8:
                self.callback_errors.append(("program", address))
                return False
            if self.image[address : address + 8] != b"\xff" * 8:
                self.callback_errors.append(("not erased", address))
                return False
            self.image[address : address + 8] = C.string_at(pointer, 8)
            self.writes.append(address)
            return True

        self.callbacks = READ(flash), READ(dss), PROGRAM(program)
        self.port = Port(*self.callbacks, None)

    def allowed(self, address, size):
        return any(
            a <= address <= b - size
            for a, b in self.extents or ((self.start, self.end),)
        )

    def begin(self, **overrides):
        self.store = C.create_string_buffer(1024)
        request = (C.c_uint32 * 4)(
            capture.MAGIC, overrides.get("snapshot", 0x7E4000), 9, 0x20000000
        )
        self.bounds = (Extent * len(self.extents or ((self.start, self.end),)))(
            *(Extent(a, b) for a, b in self.extents or ((self.start, self.end),))
        )
        return self.code.fp2_capture_store_begin(
            self.store, self.port, self.bounds, len(self.bounds), request, 12345
        )

    def finish(self):
        for _ in range(200000):
            status = self.code.fp2_capture_store_poll(self.store, self.port)
            if status:
                return status
        self.fail("writer failed to terminate")

    def test_mss_sidecar_commits_before_raw_header_and_has_own_crc(self):
        self.extents = capture.CAPTURE_EXTENTS
        self.assertTrue(self.begin())
        data = bytes((i * 17) & 255 for i in range(512))

        @READ
        def read(_, offset, output, n):
            C.memmove(output, data[offset : offset + n], n)
            return True

        attach = self.code.fp2_capture_store_attach
        attach.argtypes = [C.c_void_p, C.c_uint32, READ, C.c_void_p]
        attach.restype = C.c_bool
        self.assertTrue(attach(self.store, len(data), read, None))
        self.assertEqual(self.finish(), 1)
        self.assertEqual(self.writes[-1], capture.CAPTURE_EXTENTS[0][0])
        h = list(capture.records(self.image))[0][1]
        self.assertTrue(h["flags"] & 16)
        self.assertEqual(h["flight_address"], 0x770000)
        self.assertEqual(h["flight_bytes"], 512)
        self.assertEqual(h["flight_crc32"], zlib.crc32(data))
        self.assertEqual(bytes(self.image[0x770000:0x770200]), data)
        self.assertFalse(self.callback_errors)

    def test_explicit_raw_records_gap_before_committing_header(self):
        data = bytearray(self.snapshot)
        flags = struct.unpack_from("<I", data, 92)[0]
        struct.pack_into("<I", data, 92, flags | 32)
        self.snapshot = bytes(data)
        self.assertTrue(self.begin())
        self.assertEqual(self.finish(), 4)  # Source may now be released.
        self.assertEqual(self.image[self.start : self.start + 8], b"\xff" * 8)
        finish = self.code.fp2_capture_store_finish_gap
        finish.argtypes = [C.c_void_p, C.c_uint32, C.c_uint32]
        finish.restype = C.c_bool
        self.assertTrue(finish(self.store, 12890, 12800))
        self.assertEqual(self.finish(), 1)
        h = capture.decode_header(bytes(self.image[self.start : self.start + 512]))
        self.assertTrue(h["blocking_raw"])
        self.assertEqual(h["acquisition_gap_ms"], 12890)
        self.assertEqual(h["max_serviced_start_gap_ms"], 12800)
        self.assertEqual(self.writes[-1], self.start)
        self.assertFalse(finish(self.store, 1, 1))

    def test_compact_budget_crc_and_no_raw_overlap(self):
        self.extents = capture.COMPACT_EXTENTS
        compact = self.code.fp2_capture_store_compact
        compact.argtypes = [
            C.c_void_p,
            Port,
            C.POINTER(Extent),
            C.c_size_t,
            C.c_uint32,
            C.c_uint32,
            C.c_uint32,
            C.c_uint32,
            READ,
        ]
        compact.restype = C.c_bool
        data = bytes((i * 37) & 255 for i in range(512))

        @READ
        def read(_, offset, output, n):
            C.memmove(output, data[offset : offset + n], n)
            return True

        bounds = (Extent * 3)(*(Extent(a, b) for a, b in self.extents))
        for i in range(14):
            self.store = C.create_string_buffer(1024)
            self.assertTrue(
                compact(
                    self.store, self.port, bounds, 3, 200 + i, 1, 12345, len(data), read
                )
            )
            self.assertEqual(self.finish(), 1 if i < 13 else 2)
        found = list(capture.compact_records(self.image))
        self.assertEqual(len(found), 13)
        self.assertEqual(len(list(capture.records(self.image))), 0)
        for at, h, raw in found:
            self.assertEqual(h["record_bytes"], 1024)
            self.assertEqual(h["flight_crc32"], zlib.crc32(data))
            self.assertEqual(self.image[at + 512 : at + 1024], data)
        self.assertFalse(self.callback_errors)
        self.image[found[0][0] + 20] ^= 1
        errors = []
        self.assertEqual(
            len(list(capture.compact_records(self.image, errors=errors))), 12
        )
        self.assertEqual(len(errors), 1)
        for at in capture.slot_addresses():
            if at != 0x1C9000:
                self.assertEqual(self.image[at : at + 8], b"\xff" * 8)

    def test_batch_scan_preserves_later_records_after_bad_payload(self):
        self.assertTrue(self.begin())
        self.assertEqual(self.finish(), 1)
        self.assertTrue(self.begin())
        self.assertEqual(self.finish(), 1)
        self.image[self.start + capture.HEADER] ^= 1
        errors = []
        found = list(capture.records(self.image, self.start, self.end, errors=errors))
        self.assertEqual(len(errors), 1)
        self.assertEqual(len(found), 1)
        self.assertEqual(found[0][0], self.start + capture.SLOT)

    def test_cli_exports_later_records_after_replay_mismatch(self):
        import json
        from unittest.mock import patch, MagicMock

        self.assertTrue(self.begin())
        self.assertEqual(self.finish(), 1)
        self.assertTrue(self.begin())
        self.assertEqual(self.finish(), 1)
        with tempfile.TemporaryDirectory() as name:
            dump = Path(name) / "isolated.bin"
            dump.write_bytes(self.image)
            output = Path(name) / "extracted"
            member = dict(offset_in_package=0, size=24)
            with (
                patch(
                    "sys.argv",
                    [
                        "extract",
                        str(dump),
                        "--start",
                        hex(self.start),
                        "--end",
                        hex(self.end),
                        "--output",
                        str(output),
                    ],
                ),
                patch(
                    "tools.release.inspect_radar_package.mstr",
                    return_value=dict(images=[{}, {}, member]),
                ),
                patch.object(capture, "Native", return_value=MagicMock()),
                patch.object(
                    capture,
                    "check_recording",
                    side_effect=[
                        ValueError("first point differs"),
                        dict(identical=True),
                    ],
                ),
                patch(
                    "sim.ti_capture.replay",
                    side_effect=ValueError("unsupported isolated fixture"),
                ),
            ):
                with self.assertRaises(SystemExit) as result:
                    capture.main()
                self.assertEqual(result.exception.code, 1)
            rows = json.loads((output / "summary.json").read_text())
            self.assertEqual(len(rows), 2)
            self.assertTrue(rows[0]["errors"])
            self.assertFalse(rows[1]["errors"])
            self.assertTrue(rows[1]["identical"])
            self.assertEqual(len(list(output.glob("capture-*/points.npy"))), 2)

    def test_roundtrip_append_and_strict_dss_replay(self):
        self.assertTrue(self.begin())
        self.assertEqual(self.finish(), 1)
        self.assertEqual(self.writes[-1], self.start)  # Commit marker written last.
        found = list(capture.records(self.image, self.start, self.end))
        self.assertEqual(len(found), 1)
        address, header, raw, payload = found[0]
        self.assertEqual(header["clock_ms"], 12345)
        self.assertNotIn(
            "event_frame", header
        )  # Manifest and header equality is byte-exact.
        self.assertEqual(
            bytes.fromhex(header["phase_record_hex"]),
            capture.phase_record(bytes.fromhex(header["active_calibration_hex"])),
        )
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "recording"
            capture.export_record(
                path,
                header,
                raw,
                payload,
                dict(
                    source="isolated simulator test",
                    reference_points="host-generated fixture",
                ),
            )
            self.assertTrue(capture.check_recording(path, self.native)["identical"])
            for name, value, message in (
                ("weak_static", False, "weak_static"),
                ("weak_static", None, "weak_static"),
            ):
                previous = getattr(self.native, name)
                try:
                    setattr(self.native, name, value)
                    with self.assertRaisesRegex(ValueError, message):
                        capture.check_recording(path, self.native)
                finally:
                    setattr(self.native, name, previous)
            # The public CLI consumes the same simulator format.
            subprocess.run(
                [
                    "python3",
                    "-m",
                    "sim",
                    "replay",
                    str(path),
                    "--output",
                    str(Path(temporary) / "replay.json"),
                ],
                cwd=ROOT,
                stdout=subprocess.DEVNULL,
                check=True,
            )
            points = np.load(path / "points.npy")
            points[0, 4] += 1
            np.save(path / "points.npy", points, allow_pickle=False)
            with self.assertRaisesRegex(ValueError, "point mismatch"):
                capture.check_recording(path, self.native)
        before = bytes(self.image[address : address + capture.SLOT])
        self.assertTrue(self.begin())
        self.assertEqual(self.finish(), 1)
        self.assertEqual(self.image[address : address + capture.SLOT], before)
        self.assertEqual(
            len(list(capture.records(self.image, self.start, self.end))), 2
        )
        self.assertTrue(self.begin())
        self.assertEqual(self.finish(), 2)  # Full; no wrapping or erase.
        self.assertEqual(self.callback_errors, [])
        self.assertEqual(self.image[: self.start], b"\xff" * self.start)

    def test_flag_presets_and_unrepresentable_overrides(self):
        for flags in range(16):
            if not flags & 4:
                with self.assertRaisesRegex(ValueError, "ratio-SNR"):
                    capture_native_options(dict(flags=flags))
                continue
            options = capture_native_options(dict(flags=flags))
            self.assertEqual(
                options,
                dict(capon_lags=bool(flags & 2), weak_static=bool(flags & 8)),
            )
            native = SimpleNamespace(
                **options,
                static_elevation_groups=False,
                static_coherent_chirps=1,
                static_proposal_filter=False,
            )
            self.assertEqual(
                capture_flags_for_native(native, phase_record=bool(flags & 1)), flags
            )
        with self.assertRaisesRegex(ValueError, "unsupported capture flags"):
            capture_native_options(dict(flags=64))
        native.weak_static = False
        native.static_coherent_chirps = 8
        with self.assertRaisesRegex(ValueError, "experimental DSS overrides"):
            capture_flags_for_native(native)
        native.weak_static = True
        native.static_coherent_chirps = 4
        with self.assertRaisesRegex(ValueError, "experimental DSS overrides"):
            capture_flags_for_native(native)
        native.weak_static = None
        with self.assertRaisesRegex(ValueError, "explicit weak_static"):
            capture_flags_for_native(native)

    def test_interruption_crc_and_no_overwrite(self):
        self.assertTrue(self.begin())
        while len(self.writes) < 20:
            self.assertEqual(self.code.fp2_capture_store_poll(self.store, self.port), 0)
        self.assertEqual(self.image[self.start : self.start + 8], b"\xff" * 8)
        with self.assertRaisesRegex(ValueError, "uncommitted"):
            list(capture.records(self.image, self.start, self.end))
        self.assertEqual(
            list(
                capture.records(self.image, self.start, self.end, allow_incomplete=True)
            ),
            [],
        )
        self.assertTrue(self.begin())
        self.assertEqual(self.finish(), 3)
        self.image[:] = b"\xff" * len(self.image)
        self.assertTrue(self.begin())
        self.assertEqual(self.finish(), 1)
        self.image[self.start + 4 : self.start + 8] = b"\xff" * 4  # Torn final marker.
        with self.assertRaisesRegex(ValueError, "uncommitted"):
            list(capture.records(self.image, self.start, self.end))
        self.assertEqual(
            list(
                capture.records(self.image, self.start, self.end, allow_incomplete=True)
            ),
            [],
        )
        self.image[self.start + 4 : self.start + 8] = struct.pack("<I", 1)
        self.image[self.start + capture.HEADER + 7] ^= 1
        with self.assertRaisesRegex(ValueError, "payload CRC32"):
            list(capture.records(self.image, self.start, self.end))
        self.image[self.start + 17] ^= 1
        with self.assertRaisesRegex(ValueError, "header CRC32"):
            list(capture.records(self.image, self.start, self.end))

    def test_bad_shared_address_and_small_interval(self):
        self.assertFalse(self.begin(snapshot=0x81FF00))
        self.assertEqual(self.writes, [])
        self.end = self.start + 4096
        self.assertTrue(self.begin())
        self.assertEqual(self.finish(), 2)
        self.assertEqual(self.writes, [])
        with self.assertRaisesRegex(ValueError, "8-MiB"):
            list(capture.records(self.image[:-1], self.start, self.end))

    def test_unknown_flags_rejected_by_store_and_decoder(self):
        raw = bytearray(type(self).snapshot)
        struct.pack_into("<I", raw, 92, 64)
        self.snapshot = bytes(raw)
        self.assertFalse(self.begin())
        self.assertEqual(self.writes, [])
        header = raw[: capture.HEADER]
        struct.pack_into("<I", header, 20, 0)
        struct.pack_into("<I", header, 20, zlib.crc32(header))
        with self.assertRaisesRegex(ValueError, "flags"):
            capture.decode_header(header)

    def test_extent_map_and_capacity(self):
        import re
        from tools.release.radar_layout import CAPTURE_EXTENTS

        header = (
            ROOT / "radar/platform/iwr6843/common/radar_capture_store.h"
        ).read_text()
        pairs = re.findall(r"\{(0x[0-9a-f]+), (0x[0-9a-f]+)\}", header)
        self.assertEqual(
            tuple((int(a, 16), int(b, 16)) for a, b in pairs), CAPTURE_EXTENTS
        )
        from tools.release.radar_layout import (
            CAPTURE_RAW_EXTENTS,
            CAPTURE_COMPACT_EXTENTS,
        )

        for name, wanted in (
            ("RAW", CAPTURE_RAW_EXTENTS),
            ("COMPACT", CAPTURE_COMPACT_EXTENTS),
        ):
            block = header.split("#define FP2_CAPTURE_" + name + "_EXTENTS")[1].split(
                "\n"
            )[0]
            pairs = re.findall(r"\{(0x[0-9a-f]+),\s*(0x[0-9a-f]+)\}", block)
            self.assertEqual(tuple((int(a, 16), int(b, 16)) for a, b in pairs), wanted)
        self.assertEqual(
            list(capture.slot_addresses()), [0x6A0000, 0x392000, 0x100000, 0x1C9000]
        )
        self.extents = CAPTURE_EXTENTS
        self.image[:] = b"\xa5" * len(self.image)
        for address in capture.slot_addresses():
            self.image[address : address + capture.SLOT] = b"\xff" * capture.SLOT
        before = bytes(self.image)
        for expected in range(1, 5):
            self.assertTrue(self.begin())
            self.assertEqual(self.finish(), 1)
            self.assertEqual(len(list(capture.records(self.image))), expected)
            self.assertEqual(
                self.code.fp2_capture_store_has_next(self.store), expected < 4
            )
        self.assertTrue(self.begin())
        self.assertEqual(self.finish(), 2)
        self.assertEqual(self.callback_errors, [])
        # Every changed byte must belong to a record, not a protected/tail byte.
        for address in capture.slot_addresses():
            self.image[address : address + capture.SLOT] = before[
                address : address + capture.SLOT
            ]
        self.assertEqual(bytes(self.image), before)
        self.extents = ((0x600000, 0x700000), (0x6F0000, 0x800000))
        self.assertFalse(self.begin())  # Overlap must not allocate a slot twice.

    def test_small_extents_skipped(self):
        self.extents = (
            (0x100000, 0x101000),
            (0x400000, 0x400000 + capture.SLOT),
            (0x700000, 0x701000),
        )
        self.assertTrue(self.begin())
        self.assertEqual(self.finish(), 1)
        self.assertEqual(self.writes[-1], 0x400000)
        self.assertTrue(self.begin())
        self.assertEqual(self.finish(), 2)
        self.assertEqual(self.callback_errors, [])

    def test_offline_preparation_preserves_boot_and_configuration(self):
        from tools.bench import radar_capture_prepare as prep
        from tools.release.pack_radar_image import pack_rprc, pack_mstr, MSS, BSS, DSS

        # Minimal valid packages are unit-test data only. Source CRC/planning
        # checks execute unchanged; non-normal packages deliberately contain junk.
        mss = pack_rprc(0, [(0, bytes(64))])
        bss = pack_rprc(0, [(0, bytes(8))])
        dss = pack_rprc(0x7E0000, [(0x7E0000, bytes(8))])
        stage = pack_mstr([(MSS, mss)])
        app = pack_mstr([(MSS, mss), (BSS, bss), (DSS, dss)])
        image = bytearray(b"\xa5" * 0x800000)
        image[0x30000:0x30010] = bytes.fromhex("aa000300000000000000000000000055")
        image[0x2C0000 : 0x2C0000 + len(stage)] = stage
        image[0x2D2000 : 0x2D2000 + len(app)] = app
        image[0x540000:0x550000] = b"\xff" * 0x10000
        # A newer B trial must be retired; A is freshly armed above it.
        struct.pack_into(
            "<4I", image, 0x6A0000, prep.MAGIC, 9, 9 ^ 0xFFFFFFFF, prep.MAGIC
        )
        prepared, report = prep.prepare(bytes(image), stage, app)
        self.assertEqual(report["generation"], 10)
        self.assertEqual(len(report["slots"]), 3)
        self.assertEqual(len(report["compact_slots"]), 13)
        for at in report["compact_slots"]:
            self.assertEqual(prepared[at : at + 0x20000], b"\xff" * 0x20000)
        self.assertEqual(report["normal"], 0x560000)
        self.assertEqual(prepared[:0x100000], image[:0x100000])
        self.assertEqual(prepared[0x2C0000:0x392000], image[0x2C0000:0x392000])
        self.assertEqual(prepared[0x5D0000:0x6A0000], image[0x5D0000:0x6A0000])
        self.assertEqual(list(capture.records(prepared)), [])
        same, _ = prep.prepare(prepared, stage)
        self.assertEqual(same, prepared)  # Existing capture A/journal stay intact.

        # Reclaimed fall/sleep/model content is never validated during normal
        # boot, including after records replace the erased B header.
        changed = bytearray(prepared)
        for address in capture.slot_addresses():
            changed[address : address + capture.SLOT] = b"\x11" * capture.SLOT
        self.assertEqual(prep.boot_check(changed)["generation"], 10)
        bad = bytearray(prepared)
        bad[0x560090] ^= 1
        with self.assertRaisesRegex(ValueError, "does not select"):
            prep.boot_check(bad)
        with self.assertRaisesRegex(ValueError, "must match"):
            prep.prepare(
                bytes(image), pack_mstr([(MSS, pack_rprc(0, [(0, bytes(72))]))]), app
            )
