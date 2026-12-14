"""Run the capture-only ARM driver against timed W25Q64JV/QSPI ports.

Winbond W25Q64JV Rev N, AC table p65: tPP max 3 ms, tSE max 400 ms.
https://www.winbond.com/resource-files/W25Q64JV%20RevN%2004282026%20Plus.pdf
The model charges wire bits at the configured 10 MHz and conservatively charges
16 R4F cycles per instruction at 200 MHz. It is a bounded adapter test, not a
cycle-accurate R4F simulator. RTI reads observe that clock; they do not advance it.
"""

from pathlib import Path
import struct
import subprocess
import tempfile
import unittest

from tests.support import COMPONENT, FW, arm_prefix, require_unicorn

FLASH, QSPI, RTI = 0xC0000000, 0xC0800000, 0xFFFFFC00
PAGE = 0x6A0000


class TimedFlash:
    def __init__(
        self,
        cpu,
        *,
        stuck=False,
        corrupt=False,
        controller_stuck=False,
        controller_stuck_after_ns=None,
        initial_ms=0,
        phase_ns=0,
    ):
        from unicorn import UC_HOOK_CODE, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE

        self.cpu = cpu
        self.ns = 0
        self.initial_ms = initial_ms
        self.phase_ns = phase_ns
        self.stuck = stuck
        self.controller_stuck = controller_stuck
        self.controller_stuck_after_ns = controller_stuck_after_ns
        self.corrupt = corrupt
        self.image = bytearray(b"\xff" * 4096)
        self.wel = False
        self.prefix = None
        self.pending = None
        self.burst = None
        self.payload = bytearray()
        self.programs = []
        self.timer_reads = []
        cpu.mem_map(FLASH + PAGE, 4096)
        cpu.mem_write(FLASH + PAGE, bytes(self.image))
        cpu.mem_map(QSPI, 4096)
        cpu.mem_map(RTI & ~4095, 4096)
        self.put(QSPI + 0x40, 0x80000013)
        self.put(QSPI + 0x54, 0x203)
        self.put(QSPI + 0x64, 1)
        cpu.hook_add(UC_HOOK_CODE, self.instruction)
        cpu.hook_add(
            UC_HOOK_MEM_READ, self.read, begin=FLASH + PAGE, end=FLASH + PAGE + 4095
        )
        cpu.hook_add(
            UC_HOOK_MEM_WRITE,
            self.mapped_program,
            begin=FLASH + PAGE,
            end=FLASH + PAGE + 4095,
        )
        cpu.hook_add(UC_HOOK_MEM_READ, self.timer, begin=RTI + 0x10, end=RTI + 0x13)
        cpu.hook_add(
            UC_HOOK_MEM_READ, self.controller, begin=QSPI + 0x4C, end=QSPI + 0x4F
        )
        cpu.hook_add(
            UC_HOOK_MEM_WRITE, self.command, begin=QSPI + 0x48, end=QSPI + 0x4B
        )

    def get(self, address):
        return int.from_bytes(self.cpu.mem_read(address, 4), "little")

    def put(self, address, value):
        self.cpu.mem_write(address, struct.pack("<I", value))

    def instruction(self, *_):
        self.ns += 80  # 16 cycles / 200 MHz.

    def timer(self, *_):
        ms = (self.initial_ms + (self.phase_ns + self.ns) // 1_000_000) & 0xFFFFFFFF
        self.timer_reads.append(ms)
        self.put(RTI + 0x10, ms)

    def controller(self, *_):
        delayed = (
            self.controller_stuck_after_ns is not None
            and self.ns >= self.controller_stuck_after_ns
        )
        self.put(
            QSPI + 0x4C, int((self.controller_stuck and bool(self.programs)) or delayed)
        )

    def finish(self):
        if self.pending and not self.stuck and self.ns >= self.pending[0]:
            _, address, data = self.pending
            offset = address - PAGE
            if self.corrupt:
                data = bytes([data[0] ^ 1]) + data[1:]
            self.image[offset : offset + len(data)] = data
            self.cpu.mem_write(FLASH + PAGE, bytes(self.image))
            self.pending = None

    def read(self, _cpu, _op, address, size, _value, _context):
        self.finish()
        assert self.pending is None, "mapped read while NOR WIP"
        assert size in (1, 2, 4)
        assert self.get(QSPI + 0x54) == 0x203 and self.get(QSPI + 0x64) & 1
        assert self.get(QSPI + 0x40) == 0x80000013
        self.ns += (8 + 24 + 32) * 100  # Pessimistically restart each mapped read.

    def mapped_program(self, _cpu, _op, address, size, value, _context):
        assert size in (1, 2, 4) and self.wel and self.pending is None
        assert self.get(QSPI + 0x54) == 0x20200 and self.get(QSPI + 0x64) & 1
        offset = address - FLASH
        if self.burst is None:
            assert offset % 8 == 0
            self.burst = offset, value
            return
        first_address, first_value = self.burst
        assert offset == first_address + 4
        data = first_value.to_bytes(4, "little") + value.to_bytes(4, "little")
        assert (
            self.image[first_address - PAGE : first_address - PAGE + 8] == b"\xff" * 8
        )
        self.ns += (8 + 24 + 64) * 100
        self.pending = self.ns + 3_000_000, first_address, data
        self.programs.append((first_address, data))
        self.burst = None
        self.wel = False

    def command(self, _cpu, _op, _address, size, command, _context):
        assert size in (1, 2, 4) and not self.get(QSPI + 0x64) & 1
        width = ((command >> 19) & 127) + 1
        words = (command & 4095) + 1
        direction = (command >> 16) & 7
        value = self.get(QSPI + 0x50)
        self.ns += width * 100
        self.finish()
        if self.prefix == 5:
            assert (direction, width, words) == (1, 8, 1)
            self.put(QSPI + 0x50, int(self.pending is not None) | (int(self.wel) << 1))
            self.prefix = None
        elif self.prefix == 2:
            assert direction == 2
            if not self.payload and width == 24:
                assert self.wel and self.pending is None
                self.address = value
                self.remaining = words - 1
                assert self.remaining == self.expected_bytes
                assert 1 <= self.remaining <= 256
                assert (value & 255) + self.remaining <= 256
                assert PAGE <= value < PAGE + 4096
            else:
                assert (width, words) == (8, 1)
                self.payload.append(value & 255)
                self.remaining -= 1
                if self.remaining == 0:
                    offset = self.address - PAGE
                    assert all(
                        v == 255
                        for v in self.image[offset : offset + len(self.payload)]
                    )
                    data = bytes(self.payload)
                    self.pending = (self.ns + 3_000_000, self.address, data)
                    self.programs.append((self.address, data))
                    self.payload.clear()
                    self.wel = False
                    self.prefix = None
        elif value == 6:
            assert (direction, width, words) == (2, 8, 1)
            assert self.pending is None
            self.wel = True
        elif value == 5:
            assert (direction, width, words) == (2, 8, 2)
            self.prefix = 5
        else:
            assert value == 2, (
                "unexpected command (erasing while measuring is forbidden)"
            )
            assert (direction, width) == (2, 8)
            self.expected_bytes = words - 2
            assert 1 <= self.expected_bytes <= 256
            self.prefix = 2


class CaptureFlashTimingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        require_unicorn()
        cls.prefix = arm_prefix()
        compiler = cls.prefix + "gcc"
        cls.tmp = tempfile.TemporaryDirectory(prefix="capture-flash-")
        path = Path(cls.tmp.name)
        linker = path / "fixture.ld"
        linker.write_text("""ENTRY(flash_page_test)
MEMORY { CODE (rx) : ORIGIN = 0x100, LENGTH = 0x3ff00
 RAM (rw) : ORIGIN = 0x08000000, LENGTH = 192K }
SECTIONS { .text : { *(.text*) *(.rodata*) } > CODE
 .ARM.exidx : { *(.ARM.exidx*) } > CODE
 .data : { *(.data*) } > RAM AT > CODE
 .bss (NOLOAD) : { *(.bss*) *(COMMON) } > RAM }
""")
        elf = path / "flash.elf"
        subprocess.run(
            [
                compiler,
                "-std=c11",
                "-O2",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-pedantic",
                "-DFP2_RADAR_CAPTURE",
                "-mcpu=cortex-r4f",
                "-mthumb",
                "-mfloat-abi=hard",
                "-ffreestanding",
                "-ffunction-sections",
                "-fdata-sections",
                "-nostdlib",
                *FW.include_flags(),
                "-I" + str(COMPONENT),
                str(Path(__file__).parent / "flash_page.c"),
                str(FW / "mss_flash.c"),
                str(FW / "radar_capture_store.c"),
                "-Wl,--gc-sections,-T," + str(linker),
                "-lc",
                "-lgcc",
                "-o",
                str(elf),
            ],
            check=True,
            capture_output=True,
        )
        cls.raw = elf.read_bytes()
        cls.symbols = {
            row.split()[2]: int(row.split()[0], 16)
            for row in subprocess.check_output(
                [cls.prefix + "nm", str(elf)], text=True
            ).splitlines()
            if len(row.split()) == 3
        }

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def run_page(
        self,
        address=PAGE,
        count=256,
        *,
        readable=True,
        not_erased=False,
        store_slice=False,
        **options,
    ):
        from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, arm_const as arm

        cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
        cpu.ctl_set_cpu_model(arm.UC_CPU_ARM_CORTEX_R5F)
        for base, size in ((0, 0x40000), (0x08000000, 0x30000), (0x30000000, 0x1000)):
            cpu.mem_map(base, size)
        ph = struct.unpack_from("<I", self.raw, 28)[0]
        for i in range(struct.unpack_from("<H", self.raw, 44)[0]):
            kind, offset, virtual, _, size, *_ = struct.unpack_from(
                "<8I", self.raw, ph + 32 * i
            )
            if kind == 1 and size:
                cpu.mem_write(virtual, self.raw[offset : offset + size])
        model = TimedFlash(cpu, **options)
        if not_erased:
            model.image[0] = 0
            cpu.mem_write(FLASH + PAGE, bytes(model.image))
        payload = bytes((i * 37 + 11) & 255 for i in range(256))
        cpu.mem_write(self.symbols["flash_page_bytes"], payload)
        for register, value in zip(
            (
                arm.UC_ARM_REG_R0,
                arm.UC_ARM_REG_R1,
                arm.UC_ARM_REG_R2,
                arm.UC_ARM_REG_R3,
            ),
            (address, count, int(readable), int(store_slice)),
        ):
            cpu.reg_write(register, value)
        cpu.reg_write(arm.UC_ARM_REG_SP, 0x0802F000)
        cpu.reg_write(arm.UC_ARM_REG_LR, 0x30000001)
        cpu.emu_start(self.symbols["flash_page_test"] | 1, 0x30000000, count=500000)
        self.assertEqual(cpu.reg_read(arm.UC_ARM_REG_PC), 0x30000000)
        self.assertEqual(
            cpu.mem_read(self.symbols["capture_program_active"], 1), b"\x00"
        )
        result = bool(cpu.reg_read(arm.UC_ARM_REG_R0))
        safe = bool(cpu.mem_read(self.symbols["flash_page_readable"], 1)[0])
        return result, safe, model, payload

    def test_worst_case_full_page_and_partial_word(self):
        for address, count in ((PAGE, 256), (PAGE + 248, 8), (PAGE + 3, 17)):
            with self.subTest(count=count):
                result, safe, model, data = self.run_page(address, count)
                self.assertTrue(result and safe)
                self.assertEqual(model.programs, [(address, data[:count])])
                self.assertEqual(
                    model.image[address - PAGE : address - PAGE + count], data[:count]
                )
                self.assertGreater(model.ns, 3_000_000)
                self.assertLess(model.ns, 7_010_000)
                self.assertLess(len(set(model.timer_reads)), len(model.timer_reads))

    def test_complete_store_slice_includes_second_readback_and_crc(self):
        for phase in (0, 500000, 999999):
            with self.subTest(phase=phase):
                ok, safe, model, _ = self.run_page(store_slice=True, phase_ns=phase)
                self.assertTrue(ok and safe)
                self.assertLess(model.ns, 8_000_000)
                print(
                    f"Complete 256-byte store slice: {model.ns / 1e6:.3f} ms model bound"
                )

    def test_invalid_or_non_erased_fragment_never_programs(self):
        for options in (
            {"count": 0},
            {"count": 257},
            {"address": PAGE + 255, "count": 2},
            {"address": 0x800000},
            {"readable": False},
            {"not_erased": True},
        ):
            with self.subTest(options=options):
                result, _, model, _ = self.run_page(**options)
                self.assertFalse(result)
                self.assertEqual(model.programs, [])

    def test_stuck_nor_expires_without_mapped_read_or_retry(self):
        for count in (8, 256):
            with self.subTest(count=count):
                result, safe, model, _ = self.run_page(count=count, stuck=True)
                self.assertFalse(result or safe)
                self.assertEqual(len(model.programs), 1)
                self.assertGreaterEqual(model.ns, 7_000_000)
                self.assertLess(model.ns, 7_010_000)

    def test_timer_wrap_and_readback_failure(self):
        for options in (
            {"initial_ms": 0xFFFFFFFE},
            {"phase_ns": 1},
            {"phase_ns": 500_000},
            {"phase_ns": 999_999},
        ):
            with self.subTest(options=options):
                result, safe, model, _ = self.run_page(**options)
                self.assertTrue(result and safe)
                self.assertLess(model.ns, 7_010_000)
        result, safe, _, _ = self.run_page(corrupt=True)
        self.assertFalse(result)
        self.assertTrue(safe)

    def test_controller_timeout_is_bounded_and_leaves_nor_unreadable(self):
        result, safe, model, _ = self.run_page(controller_stuck=True)
        self.assertFalse(result or safe)
        self.assertEqual(len(model.programs), 1)
        self.assertLess(model.ns, 7_010_000)

    def test_controller_stalling_near_deadline_cannot_restart_its_timeout(self):
        for delay in (4_900_000, 6_900_000):
            for phase in (0, 500_000, 999_999):
                with self.subTest(delay=delay, phase=phase):
                    result, safe, model, _ = self.run_page(
                        stuck=True, phase_ns=phase, controller_stuck_after_ns=delay
                    )
                    self.assertFalse(result or safe)
                    self.assertLess(model.ns, 7_010_000)
                    self.assertEqual(len(model.programs), 1)
