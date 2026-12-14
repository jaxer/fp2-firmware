"""C674x engine: packet decoding, instruction semantics and pipeline timing."""

import unittest
from unittest.mock import patch

from sim.emulation import c674x
from sim.emulation.c674x import NativeReplay


def ins(pc, op, args, unit="L1", pred=None, protected=False):
    return (pc, pred, op, unit, args, protected)


class NativePacketTests(unittest.TestCase):
    def test_dmv_packet_latency_and_predicates(self):
        packets = {
            0x100: [
                ins(0x100, "dmv", ["a1", "a0", "a3:a2"], "S1"),
                ins(0x102, "mvk", ["7", "a1"], "S2"),
            ],
            0x104: [ins(0x104, "stw", ["a2", "*a4"], "D1")],
            0x108: [ins(0x108, "stw", ["a3", "*+a4(4)"], "D1")],
            0x10C: [ins(0x10C, "dmv", ["a3", "a2", "a2:a1"], "S1")],
            0x110: [ins(0x110, "dmv", ["a0", "a0", "a2:a1"], "S1", "[!b0]")],
            0x114: [ins(0x114, "stw", ["a2", "*+a4(8)"], "D1")],
            0x118: [ins(0x118, "stw", ["a1", "*+a4(12)"], "D1")],
            0x11C: [ins(0x11C, "nop", ["1"])],
        }
        replay = NativeReplay(packets)
        replay.map_zero(0x1000, 16)
        replay.R.update(a0=0xFFFFFFFF, a1=0x76543210, a4=0x1000, b0=1)
        replay.run(0x100, 0x11C)
        self.assertEqual(
            [replay.access(0x1000 + 4 * i, 4) for i in range(4)],
            [0xFFFFFFFF, 0x76543210, 0x76543210, 0xFFFFFFFF],
        )
        replay.close()

    def test_lmbd_matches_bit_search(self):
        import random

        values = [0, 0xFFFFFFFF, 0x80000000, 1] + [1 << i for i in range(32)]
        values += [random.Random(i).getrandbits(32) for i in range(1000)]
        for selector in (0, 1, 2, 3):
            replay = NativeReplay(
                {
                    0x100: [ins(0x100, "lmbd", [str(selector), "a0", "a1"])],
                    0x104: [ins(0x104, "nop", ["1"])],
                }
            )
            for value in values:
                replay.R["a0"] = value
                replay.R["a1"] = 99
                replay.run(0x100, 0x108)
                expected = next(
                    (i for i in range(32) if (value >> (31 - i)) & 1 == selector & 1),
                    32,
                )
                self.assertEqual(replay.R["a1"], expected)
            replay.close()

    def test_explicit_memory_and_delayed_boundary_reads(self):
        packets = {
            0x100: [ins(0x100, "b", ["0x300"], "S2")],
            0x104: [ins(0x104, "ldw", ["*a4", "a6"], "D1")],
            0x108: [ins(0x108, "nop", ["4"])],
        }
        replay = NativeReplay(packets)
        replay.R.update(a4=0x1000, b3=0x400)
        replay.access(0x1000, 4, 0x12345678)
        observed = []

        def boundary(cpu):
            observed.append(cpu.R["a6"])
            cpu.R["a4"] = 42
            return cpu.R["b3"]

        self.assertEqual(replay.run(0x100, 0x400, {0x300: boundary}), 42)
        self.assertEqual(observed, [0x12345678])
        with self.assertRaisesRegex(ValueError, "unmapped"):
            replay.read(0xDEADBEEF, 1)
        replay.close()

    def test_software_pipeline_mask_and_integer_chain(self):
        packets = {
            0x100: [ins(0x100, "mvk", ["3", "ilc"])],
            0x104: [ins(0x104, "sploop", ["4"])],
            0x108: [ins(0x108, "spmask", ["L1"]), ins(0x10A, "mvk", ["0", "a0"], "L1")],
            0x10C: [ins(0x10C, "add", ["1", "a0", "a0"], "S1")],
            0x110: [ins(0x110, "spkernel", ["0", "0"])],
            0x114: [ins(0x114, "stw", ["a0", "*a4"], "D1")],
        }
        replay = NativeReplay(packets)
        replay.R["a4"] = 0x1000
        replay.run(0x100, 0x118)
        self.assertEqual(replay.access(0x1000, 4), 3)
        replay.close()

    def test_dma_forward_copy_and_strides(self):
        replay = NativeReplay({0x100: [ins(0x100, "nop", ["1"])]})
        replay.write(0x1000, bytes(range(20)))
        replay.map_zero(0x2000, 10)
        replay.copy_strided(0x1000, 0x2000, 2, 4, 4, 2)
        self.assertEqual(replay.read(0x2000, 8), bytes([0, 1, 4, 5, 8, 9, 12, 13]))
        replay.copy(0x1004, 0x1000, 16)
        self.assertEqual(replay.read(0x1000, 16), bytes(range(4, 20)))
        replay.close()

    def test_register_byte_offsets_and_packed_comparisons(self):
        packets = {
            0x100: [
                ins(0x100, "ldw", ["*+b8(b18)", "a4"], "D2"),
                ins(0x102, "max2", ["a0", "a1", "a2"]),
                ins(0x103, "cmpeq2", ["a0", "a1", "a3"], "S1"),
            ],
            0x104: [ins(0x104, "nop", ["5"])],
        }
        replay = NativeReplay(packets)
        replay.map_zero(0x1000, 64)
        replay.access(0x100C, 4, 0x76543210)
        replay.R.update(b8=0x1000, b18=12, a0=0xFFFE0003, a1=0x00040003)
        replay.run(0x100, 0x108)
        self.assertEqual(replay.R["a4"], 0x76543210)
        self.assertEqual(replay.R["a2"], 0x00040003)
        self.assertEqual(replay.R["a3"], 1)
        replay.close()

    def test_table_seed_address_uses_input_fraction(self):
        # Two inputs in the same eight-bit table-address bucket must share
        # a seed. Full-precision division followed by truncation cannot do so.
        import struct

        packets = {
            0x100: [ins(0x100, "rcpsp", ["a0", "a4"], "S1")],
            0x104: [ins(0x104, "nop", ["2"])],
        }
        replay = NativeReplay(packets, table_seeds=True)
        values = []
        for word in (0x3F912345, 0x3F917FFE):
            replay.R["a0"] = word
            replay.run(0x100, 0x108)
            values.append(replay.R["a4"])
        self.assertEqual(values[0], values[1])
        x = struct.unpack("<f", struct.pack("<I", 0x3F910000))[0]
        estimate = struct.unpack("<Q", struct.pack("<d", 1 / x))[0]
        expected = struct.unpack(
            "<d", struct.pack("<Q", (estimate + (1 << 43)) & 0xFFFFF00000000000)
        )[0]
        self.assertEqual(values[0], struct.unpack("<I", struct.pack("<f", expected))[0])
        replay.close()

    def test_single_precision_rounding(self):
        packets = {
            0x100: [ins(0x100, "addsp", ["a0", "a1", "a2"])],
            0x104: [ins(0x104, "nop", ["4"])],
            0x108: [ins(0x108, "stw", ["a2", "*a4"], "D1")],
        }
        replay = NativeReplay(packets)
        replay.R.update(a0=0x4B800000, a1=0x3F800000, a4=0x1000)
        replay.run(0x100, 0x10C)
        self.assertEqual(
            replay.access(0x1000, 4), 0x4B800000
        )  # 2**24 + 1 ties to even.
        replay.close()

    def test_rotate_latency_is_two_cycles(self):
        packets = {
            0x100: [ins(0x100, "rotl", ["a0", "0", "a1"], "M1")],
            0x104: [ins(0x104, "add", ["a1", "3", "a2"])],
            0x108: [ins(0x108, "add", ["a1", "4", "a3"])],
            0x10C: [ins(0x10C, "nop", ["2"])],
        }
        replay = NativeReplay(packets)
        replay.R.update(a0=17, a1=2)
        replay.run(0x100, 0x110)
        self.assertEqual((replay.R["a2"], replay.R["a3"]), (5, 21))
        replay.close()

    def test_observer_preserves_packet_and_delayed_read_timing(self):
        packets = {
            0x100: [ins(0x100, "rotl", ["a0", "0", "a1"], "M1")],
            0x104: [ins(0x104, "add", ["a1", "3", "a2"])],
            0x108: [ins(0x108, "nop", ["2"])],
        }
        replay = NativeReplay(packets)
        replay.R.update(a0=17, a1=2)
        observed = []
        replay.run(
            0x100, 0x10C, observers={0x104: lambda cpu: observed.append(cpu.R["a1"])}
        )
        self.assertEqual(observed, [2])
        self.assertEqual(replay.R["a2"], 5)
        self.assertEqual(replay.cycles, 4)
        replay.close()

    def test_double_multiply_high_word_sampling(self):
        packets = {
            0x100: [ins(0x100, "mpydp", ["a1:a0", "b1:b0", "a3:a2"], "M1")],
            0x104: [
                ins(0x104, "mvk", ["0x40000000", "a1"]),
                ins(0x106, "mvk", ["0x40200000", "b1"], "L2"),
            ],
            0x108: [ins(0x108, "nop", ["10"])],
        }
        replay = NativeReplay(packets)
        # Both low words issue on E1. Right.high is 3.0 on E2, then
        # becomes 8.0; left.high is overwritten to 2.0 before E3.
        replay.R.update(a0=0, a1=0x3FF00000, b0=0, b1=0x40080000)
        replay.run(0x100, 0x10C)
        self.assertEqual((replay.R["a3"], replay.R["a2"]), (0x40180000, 0))
        replay.close()

    def test_integer_double_conversion_latency(self):
        packets = {
            0x100: [ins(0x100, "intdp", ["a0", "a3:a2"])],
            0x104: [ins(0x104, "nop", ["2"])],
            0x108: [ins(0x108, "mv", ["a3", "a5"])],
            0x10C: [ins(0x10C, "nop", ["3"])],
        }
        replay = NativeReplay(packets)
        replay.R.update(a0=2, a2=0, a3=17)
        replay.run(0x100, 0x110)
        self.assertEqual(replay.R["a5"], 17)
        self.assertEqual((replay.R["a3"], replay.R["a2"]), (0x40000000, 0))
        replay.close()

    def test_predicated_while_pipeline_drains(self):
        packets = {
            0x100: [ins(0x100, "sploopw", ["1"], pred="[b1] ")],
            0x104: [ins(0x104, "nop", ["1"])],
            0x108: [
                ins(0x108, "spmask", ["L1"]),
                ins(0x10A, "mv", ["a3", "a4"], "L1"),
                ins(0x10C, "sub", ["b5", "b4", "b5"], "D2"),
            ],
            0x110: [
                ins(0x110, "add", ["1", "a4", "a4"], "L1"),
                ins(0x112, "cmplt", ["0", "b5", "b0"], "L2"),
            ],
            0x114: [
                ins(0x114, "or", ["0", "a4", "a3"], "S1", "[b1] "),
                ins(0x116, "mvk", ["0", "b1"], "S2", "[!b0] "),
            ],
            0x118: [ins(0x118, "nop", ["2"])],
            0x11C: [ins(0x11C, "spkernel", ["0", "0"])],
        }
        replay = NativeReplay(packets)
        for required, budget in ((1024, 256), (1000, 256), (1, 256), (1284, 333)):
            replay.R.update(b1=1, b5=required, b4=budget, a3=0)
            replay.run(0x100, 0x120)
            self.assertEqual(replay.R["a3"], (required + budget - 1) // budget)
        replay.close()

    def test_unknown_opcode_and_malformed_registers_fail(self):
        for register in ("b-16", "a32", "not_a_control"):
            with self.assertRaisesRegex(ValueError, "Invalid decoded register"):
                NativeReplay({0x100: [ins(0x100, "mv", ["a0", register])]})
        replay = NativeReplay({0x100: [ins(0x100, "unsupported_test_opcode", [])]})
        with self.assertRaisesRegex(ValueError, "unsupported opcode"):
            replay.run(0x100, 0x104)
        replay.close()


class CompactRegisterTests(unittest.TestCase):
    def decode(self, listing):
        with patch.object(c674x, "read_dsp_listing", return_value=listing):
            return c674x.read_c674x_packets(None, None, 0xE06940, 0xE06980)

    def test_rs_preserves_fixed_predicate_and_restores_explicit_move(self):
        # These instructions share an RS=1 fetch packet.
        # b0 is already fixed; GNU has incorrectly added 16 to the move's b4.
        packets = self.decode("""
  e06954: 8247       mv .L2 b20,b20
  e06956: 4d89       cmplt .L2 b18,b19,b0
  e06958: 02ca65e3   || sub .S2 b19,b18,b5
  e0695c: e5080880   <fetch packet header 0xe5080880>
""")
        self.assertEqual(packets[0xE06954][0][4], ["b20", "b4"])
        self.assertEqual(packets[0xE06956][0][4], ["b18", "b19", "b0"])

    def test_already_low_explicit_register_is_not_subtracted_again(self):
        packets = self.decode("""
  e06954: 8247       mv .L2 b20,b4
  e06956: 0006       mv .L1 a0,b20
  e0695c: e5080880   <fetch packet header 0xe5080880>
""")
        self.assertEqual(packets[0xE06954][0][4], ["b20", "b4"])
        self.assertEqual(packets[0xE06956][0][4], ["a0", "b20"])

    def test_rs_off_keeps_high_registers(self):
        packets = self.decode("""
  e06954: 8247       mv .L2 b20,b20
  e06956: 4d89       cmplt .L2 b18,b19,b0
  e0695c: e5000880   <fetch packet header 0xe5000880>
""")
        self.assertEqual(packets[0xE06954][0][4], ["b20", "b20"])
        self.assertEqual(packets[0xE06956][0][4], ["b18", "b19", "b0"])
