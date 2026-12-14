"""Synthetic, isolated ARM sequences: sub-three-point birth and exact flight replay."""

from pathlib import Path
import struct
import subprocess
import tempfile
import unittest

from sim.flight import decode, replay
from tests.support import COMPONENT, FW, ROOT, arm_prefix, require_unicorn
from tools.release.pack_radar_image import pack_rprc

HERE = Path(__file__).parent


class FlightReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        require_unicorn()
        cls.prefix = arm_prefix()
        compiler = cls.prefix + "gcc"
        cls.tmp = tempfile.TemporaryDirectory(prefix="mss-flight-")
        p = Path(cls.tmp.name)
        cls.directory = p
        ld = p / "fixture.ld"
        ld.write_text("""ENTRY(flight_test_init)
MEMORY { CODE (rx) : ORIGIN = 0x100, LENGTH = 0x3ff00
 RAM (rw) : ORIGIN = 0x08000000, LENGTH = 192K }
SECTIONS { .text : { *(.text*) *(.rodata*) } > CODE
 .ARM.exidx : { *(.ARM.exidx*) } > CODE
 .data : { __data_start = .; *(.data*) __data_end = .; } > RAM AT > CODE
 .bss (NOLOAD) : { *(.bss*) *(COMMON) end = .; } > RAM }
""")
        cls.elf = p / "flight.elf"
        flight = p / "flight.c"
        flight.write_text(
            (FW / "mss_flight.c").read_text()
            + "\n"
            + (HERE / "flight_read_reference.inc").read_text()
        )
        kernels = "mss_flight radar host_link mailbox posture person_detection mss_fall mss_fall_presence".split()
        subprocess.run(
            [
                compiler,
                "-std=c11",
                "-O2",
                "-ffp-contract=off",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-pedantic",
                "-DFP2_RADAR_CAPTURE",
                "-mcpu=cortex-r4f",
                "-mthumb",
                "-mfloat-abi=hard",
                "-ffreestanding",
                *FW.include_flags(),
                "-I" + str(COMPONENT),
                "-nostdlib",
                "-Wl,-T," + str(ld),
                str(HERE / "flight.c"),
                *[
                    str(flight if k == "mss_flight" else FW / (k + ".c"))
                    for k in kernels
                ],
                "-Wl,--start-group",
                "-lm",
                "-lc",
                "-lgcc",
                "-lnosys",
                "-Wl,--end-group",
                "-o",
                str(cls.elf),
            ],
            check=True,
            capture_output=True,
        )
        raw = cls.elf.read_bytes()
        ph = struct.unpack_from("<I", raw, 28)[0]
        n = struct.unpack_from("<H", raw, 44)[0]
        sections = []
        for i in range(n):
            kind, offset, virtual, physical, size, mem, flags, align = (
                struct.unpack_from("<8I", raw, ph + 32 * i)
            )
            if kind == 1 and size:
                sections.append((virtual, raw[offset : offset + size]))
        # Fixture's data load is virtual because the test has no hardware boot.
        cls.rprc = pack_rprc(0x104, sections)
        cls.symbols = {
            line.split()[2]: int(line.split()[0], 16)
            for line in subprocess.check_output(
                [cls.prefix + "nm", str(cls.elf)], text=True
            ).splitlines()
            if len(line.split()) == 3 and line.split()[0] != "U"
        }

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_subthreshold_birth_presence_and_wrapped_ring_replay(self):
        from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_HOOK_CODE, arm_const as a

        u = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
        instructions = [0]
        hook = u.hook_add(
            UC_HOOK_CODE, lambda *_: instructions.__setitem__(0, instructions[0] + 1)
        )
        for addr, n in ((0, 0x40000), (0x08000000, 0x30000), (0x30000000, 0x100000)):
            u.mem_map(addr, n)
        c = 24
        for _ in range(struct.unpack_from("<I", self.rprc, 12)[0]):
            addr, n, *_ = struct.unpack_from("<Q4I", self.rprc, c)
            c += 24
            u.mem_write(addr, self.rprc[c : c + n])
            c = (c + n + 7) & ~7
        u.reg_write(a.UC_ARM_REG_C1_C0_2, 0xF << 20)
        u.reg_write(a.UC_ARM_REG_FPEXC, 1 << 30)

        def call(name, *args):
            for reg, v in zip(
                (a.UC_ARM_REG_R0, a.UC_ARM_REG_R1, a.UC_ARM_REG_R2, a.UC_ARM_REG_R3),
                args,
            ):
                u.reg_write(reg, v)
            u.reg_write(a.UC_ARM_REG_SP, 0x300E0000)
            u.reg_write(a.UC_ARM_REG_LR, 0x300F0001)
            u.emu_start(
                self.symbols[name] | 1, 0x300F0000, count=20000000, timeout=5000000
            )
            self.assertEqual(u.reg_read(a.UC_ARM_REG_PC), 0x300F0000)
            return u.reg_read(a.UC_ARM_REG_R0)

        call("flight_test_init")
        events = []
        for i in range(1, 104):
            e = call("flight_test_step", i, 0 if i <= 100 else 2)
            if e:
                events.append((i, e))
        self.assertIn((101, 1), events)
        self.assertTrue(any(frame == 102 and e & 2 for frame, e in events))
        self.assertTrue(any(e & 4 for frame, e in events))
        n = call("flight_test_freeze")
        self.assertTrue(call("fp2_mss_flight_read", 0, 0, 0x30010000, n))
        data = bytes(u.mem_read(0x30010000, n))
        h, state, rows, model = decode(data)
        self.assertTrue(call("flight_read_reference", 0, 0, 0x30040000, n))
        self.assertEqual(bytes(u.mem_read(0x30040000, n)), data)
        import random

        rng = random.Random(2301)
        for _ in range(1000):
            at = rng.randrange(n + 1)
            size = rng.randrange(min(257, n - at) + 1)
            self.assertTrue(call("fp2_mss_flight_read", 0, at, 0x30010000, size))
            self.assertTrue(call("flight_read_reference", 0, at, 0x30040000, size))
            self.assertEqual(
                bytes(u.mem_read(0x30010000, size)), bytes(u.mem_read(0x30040000, size))
            )
        instructions[0] = 0
        self.assertTrue(call("fp2_mss_flight_read", 0, 0, 0x30010000, n))
        milliseconds = instructions[0] * 16 / 200000
        print(
            f"Flight stage: {n} bytes, {instructions[0]} ARM instructions, {milliseconds:.3f} ms at 16 cycles/instruction"
        )
        self.assertLess(milliseconds, 6)

        self.assertGreater(h["first_frame"], 1)  # The ring really wrapped.
        self.assertLess(h["first_frame"], 101)
        self.assertTrue(
            all(struct.unpack_from("<I", r["row"], 12)[0] < 3 for r in rows)
        )
        result = replay(data, self.rprc)
        self.assertTrue(result["identical"])
        self.assertGreaterEqual(result["frames"], 20)
        bad = bytearray(data)
        last = 512 + h["state_bytes"] + h["ring_bytes"] - len(rows[-1]["tracks"])
        bad[last] ^= 1
        with self.assertRaisesRegex(ValueError, "decision differs"):
            replay(bytes(bad), self.rprc)
        falls = []
        for i in range(104, 221):
            if call("flight_test_step", i, 0) & 8:
                falls.append(i)
        self.assertEqual(len(falls), 1)
        n = call("flight_test_freeze")
        self.assertTrue(call("fp2_mss_flight_read", 0, 0, 0x30010000, n))
        negative = bytes(u.mem_read(0x30010000, n))
        _, _, tail, _ = decode(negative)
        self.assertTrue(any(r["events"] & 8 for r in tail))
        self.assertTrue(replay(negative, self.rprc)["identical"])
        n = call("flight_maximum_stage_fixture")
        instructions[0] = 0
        self.assertTrue(call("fp2_mss_flight_read", 0, 0, 0x30010000, n))
        maximum = instructions[0] * 16 / 200000
        print(
            f"Maximum flight stage: {n} bytes, {instructions[0]} instructions, {maximum:.3f} ms model bound"
        )
        self.assertLess(maximum, 10)
        self.assertTrue(call("flight_read_reference", 0, 0, 0x30040000, n))
        self.assertEqual(
            bytes(u.mem_read(0x30010000, n)), bytes(u.mem_read(0x30040000, n))
        )
        u.hook_del(hook)


class EventCounterTests(unittest.TestCase):
    def test_persistent_counters_reset_full_busy_and_torn_commit(self):
        with tempfile.TemporaryDirectory(prefix="mss-event-") as name:
            exe = Path(name) / "events"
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
                    *FW.include_flags(),
                    "-I" + str(COMPONENT),
                    str(HERE / "capture_events.c"),
                    str(FW / "radar_capture_store.c"),
                    str(ROOT / "loader/core/release.c"),
                    "-o",
                    str(exe),
                ],
                check=True,
            )
            subprocess.run([exe], check=True)
