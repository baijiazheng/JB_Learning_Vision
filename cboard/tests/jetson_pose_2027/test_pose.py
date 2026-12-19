from pathlib import Path
import sys
import struct
import math
import unittest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "tools"))
from jetson_pose_receive import PoseParser, crc16, FRAME

GOLDEN = bytes.fromhex((HERE / "golden.hex").read_text())


class TestPose(unittest.TestCase):
    def test_layout(self):
        p = PoseParser()
        self.assertEqual(FRAME.size, 56)
        self.assertEqual(p.feed(GOLDEN), [(0x12345678, 0x9abcdef0, 1., 0., 0., 0., .5, -.25, .125, 1.25, -2.5, 3.75)])

    def test_every_split(self):
        for i in range(len(GOLDEN)+1):
            p = PoseParser()
            self.assertEqual(len(p.feed(GOLDEN[:i]) + p.feed(GOLDEN[i:])), 1)

    def test_byte_stream(self):
        p = PoseParser()
        for b in GOLDEN * 3:
            p.feed(bytes([b]))
        self.assertEqual(p.valid, 3)

    def test_crc_and_header_recovery(self):
        p = PoseParser()
        bad = bytearray(GOLDEN)
        bad[30] ^= 1
        header = bytearray(GOLDEN)
        header[4] = 2
        self.assertEqual(len(p.feed(b"noise" + bad + header + GOLDEN * 2)), 2)
        self.assertEqual(p.bad_crc, 1)
        self.assertEqual(p.bad_header, 1)

    def test_invalid_data(self):
        p = PoseParser()
        raw = bytearray(GOLDEN)
        struct.pack_into("<f", raw, 42, math.nan)
        struct.pack_into("<H", raw, 54, crc16(raw[:54]))
        self.assertEqual(p.feed(raw), [])
        self.assertEqual(p.bad_data, 1)

    def test_noise_buffer_bound(self):
        p = PoseParser()
        p.feed(b"x" * 100000)
        self.assertLessEqual(len(p.buffer), 3)
        self.assertEqual(len(p.feed(GOLDEN)), 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
