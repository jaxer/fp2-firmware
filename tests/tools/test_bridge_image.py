"""Isolated Xtensa/RAM-plan boundary cases; no port, image dump or device."""

import struct
import unittest
from tools.release import bridge_image as image


def executable(*segments, entry=image.IRAM[0], kind=2, machine=94):
    """Project-authored ELF32 unit bytes; segments are (address, data, memory_size, flags)."""
    offset = 52 + 32 * len(segments)
    headers = []
    bodies = []
    for address, data, memory_size, flags in segments:
        headers.append(
            struct.pack(
                "<8I", 1, offset, address, address, len(data), memory_size, flags, 4
            )
        )
        bodies.append(data)
        offset += len(data)
    return struct.pack(
        "<16sHHIIIIIHHHHHH",
        b"\x7fELF\x01\x01\x01",
        kind,
        machine,
        1,
        entry,
        52,
        0,
        0,
        52,
        32,
        len(segments),
        0,
        0,
        0,
    ) + b"".join(headers + bodies)


class BridgeImageTests(unittest.TestCase):
    def test_exact_upload_plan_pads_iram_word_tails_and_xors_only_payload(self):
        raw = executable((image.IRAM[0], b"abc", 4, 5), (image.DRAM[0], b"\x01", 4, 6))
        entry, segments = image.elf_segments(raw)
        self.assertEqual(entry, 0x40090000)
        self.assertEqual(
            image.memory_commands(entry, segments),
            [
                (5, struct.pack("<4I", 4, 1, 512, 0x40090000), 0, True),
                (7, struct.pack("<4I", 4, 0, 0, 0) + b"abc\0", 0x8F, True),
                (5, struct.pack("<4I", 4, 1, 512, 0x3FFB0000), 0, True),
                (7, struct.pack("<4I", 4, 0, 0, 0) + b"\x01\0\0\0", 0xEE, True),
                (6, struct.pack("<2I", 0, 0x40090000), 0, False),
            ],
        )

    def test_blocks_keep_sequence_and_no_wait_for_final_entry(self):
        entry, segments = image.elf_segments(
            executable((image.IRAM[0], b"x" * 513, 516, 5))
        )
        commands = image.memory_commands(entry, segments)
        self.assertEqual(
            commands[0], (5, struct.pack("<4I", 516, 2, 512, 0x40090000), 0, True)
        )
        self.assertEqual(
            commands[1], (7, struct.pack("<4I", 512, 0, 0, 0) + b"x" * 512, 0xEF, True)
        )
        self.assertEqual(
            commands[2], (7, struct.pack("<4I", 4, 1, 0, 0) + b"x\0\0\0", 0x97, True)
        )
        self.assertFalse(commands[-1][-1])

    def test_runtime_ranges_and_program_header_policies_stay_bounded(self):
        valid = executable((image.IRAM[0], b"\x00" * 4, 4, 5))
        cases = [
            b"",
            valid[:51],
            valid[:-1],
            executable((image.IRAM[0], b"1234", 4, 5), machine=40),
            executable((image.IRAM[0], b"1234", 4, 5), kind=3),
            executable((image.IRAM[0], b"1234", 4, 5), entry=image.IRAM[0] + 4),
            executable((image.IRAM[0], b"1234", 3, 5)),
            executable((image.IRAM[0], b"1234", 0, 5)),
            executable((image.IRAM[0], b"1234", 4, 4)),
            executable((image.IRAM[0], b"1234", 4, 5), (image.IRAM[0], b"x", 1, 5)),
            executable((image.IRAM[0], b"1234", 4, 5), (0x20000000, b"x", 1, 6)),
            executable((image.IRAM[0], b"1234", image.IRAM[1] - image.IRAM[0] + 1, 5)),
        ]
        for raw in cases:
            with self.subTest(case=raw[:64]), self.assertRaises(ValueError):
                image.elf_segments(raw)
        # Runtime range is deliberately wider than the build script's link allocation.
        image.elf_segments(
            executable((image.IRAM[0], b"x", 1, 5), (image.IRAM[1] - 4, b"y" * 4, 4, 5))
        )
        physical = bytearray(valid)
        struct.pack_into("<I", physical, 52 + 12, image.IRAM[0] + 4)
        with self.assertRaises(ValueError):
            image.elf_segments(physical)

    def test_unaligned_and_padded_overflow_commands_are_rejected(self):
        for address, data in [
            (image.IRAM[0] + 1, b"x"),
            (image.IRAM[1] - 1, b"x"),
            (image.DRAM[1], b"x"),
            (image.IRAM[1] - 4, b"xxxxx"),
        ]:
            with self.subTest(address=address), self.assertRaises(ValueError):
                image.memory_commands(image.IRAM[0], [dict(address=address, data=data)])

    def test_existing_callers_keep_the_same_public_helpers(self):
        from tools.device import ram_bridge

        self.assertIs(ram_bridge.elf_segments, image.elf_segments)
        self.assertIs(ram_bridge.memory_commands, image.memory_commands)
