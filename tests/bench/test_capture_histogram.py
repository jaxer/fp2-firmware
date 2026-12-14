import struct
import unittest
import zlib
from tools.bench.radar_capture_extract import event_counters


class HistogramTests(unittest.TestCase):
    def test_v2_tail_is_crc_protected_and_version_one_still_loads(self):
        image = bytearray(b"\xff" * 0x800000)
        at = 0x511000
        words = [0x31545645, 2, at, 1, 2, 3, 4, 5, 6, 7, 8, 0, 42, 0, 0, 0]
        row = bytearray(struct.pack("<16I", *words))
        struct.pack_into("<6H", row, 52, 500, 40, 30, 20, 9, 1)
        struct.pack_into("<I", row, 44, zlib.crc32(row))
        image[at : at + 64] = row
        parsed = event_counters(image)
        self.assertEqual(
            parsed["minute_histograms"],
            [dict(boot=1, minute=42, counts=[500, 40, 30, 20, 9, 1])],
        )
        image[at + 63] ^= 1
        self.assertEqual(event_counters(image)["torn_entries"], 1)
        words[1] = 1
        row = bytearray(struct.pack("<16I", *words))
        struct.pack_into("<I", row, 44, zlib.crc32(row[:44]))
        image[at : at + 64] = row
        self.assertEqual(event_counters(image)["counters"]["boots"], 1)
        self.assertEqual(event_counters(image)["minute_histograms"], [])
