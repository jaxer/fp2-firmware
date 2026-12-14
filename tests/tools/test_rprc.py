"""RPRC image packing and parsing on small images built in the test."""

import hashlib
import random
import struct
import unittest
from tools.release.rprc import inspect, sections
from tools.release.pack_radar_image import pack_rprc


class RprcTests(unittest.TestCase):
    def test_order_and_data_survive_padding_and_embedded_extents(self):
        rng = random.Random(6843)
        for case in range(300):
            loads = [
                (0x1000 + i * 0x100, rng.randbytes(rng.randrange(1, 128)))
                for i in range(1 + case % 5)
            ]
            image = pack_rprc(0x1000, loads)
            info, actual = sections(image)
            self.assertEqual(actual, loads)
            self.assertEqual(info["entrypoint"], 0x1000)
            embedded = inspect(b"prefix!!" + image + b"trailer!", 8, len(image))
            self.assertEqual(
                [x["load_address"] for x in embedded["sections"]], [a for a, _ in loads]
            )
            self.assertEqual(
                [x["sha256"] for x in embedded["sections"]],
                [hashlib.sha256(b).hexdigest() for _, b in loads],
            )

    def test_truncation_magic_counts_and_section_bounds_are_rejected(self):
        image = pack_rprc(0x1000, [(0x1000, b"project fixture")])
        for size in (0, 20, 25, 48, len(image) - 1):
            with self.subTest(size=size), self.assertRaises(ValueError):
                sections(image[:size])
        for offset, value in ((0, 0), (12, 0), (12, 129), (32, 100000)):
            broken = bytearray(image)
            struct.pack_into("<I", broken, offset, value)
            with (
                self.subTest(offset=offset, value=value),
                self.assertRaises(ValueError),
            ):
                sections(broken)
