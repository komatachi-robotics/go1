"""Offline and loopback-free replay tests for the Go1 cloud reader."""
import os
import struct
import subprocess
import unittest
from collections import namedtuple

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import cloud_check as check

Field = namedtuple("Field", "name offset datatype count")
Cloud = namedtuple("Cloud", "header width height point_step row_step fields is_bigendian data")
Header = namedtuple("Header", "frame_id seq stamp")


def cloud(*points):
    fields = [Field(k, 4*i, 7, 1) for i, k in enumerate("xyz")]
    data = b"".join(struct.pack("<fff20x", *p) for p in points)
    return Cloud(Header("trunk", 1, None), len(points), 1, 32, len(data), fields, False, data)


class Perception(unittest.TestCase):
    def test_strict_layout(self):
        c = cloud((0.3, 0.1, 0.0))
        for bad in [c._replace(data=c.data[:-1]), c._replace(is_bigendian=True),
                    c._replace(fields=c.fields[1:]), c._replace(row_step=16),
                    c._replace(header=Header("camera", 1, None)), cloud(),
                    cloud((float("nan"), 0., 0.))]:
            with self.assertRaises(ValueError):
                check.xyz(bad)

    def test_sequence_and_freshness(self):
        s = check.Stream()
        self.assertFalse(s.live(1.0))
        self.assertTrue(s.accept(10, 100, 1., b"a"))
        self.assertFalse(s.accept(10, 101, 1.1, b"b"))
        self.assertFalse(s.accept(11, 99, 1.2, b"b"))
        self.assertFalse(s.accept(12, 102, 1.3, b"a"))
        self.assertEqual(s.reasons, {"sequence": 1, "timestamp": 1, "unchanged_xyz": 1})
        self.assertFalse(s.live(1.6))
        self.assertTrue(s.accept(13, 103, 1.7, b"c"))
        self.assertTrue(s.live(1.8))
        self.assertFalse(s.live(2.3))

    def test_repeatability_only_counts_shared_cells(self):
        s = check.Stream()
        s.measure(bytes([0, 100, 150, 128]) + bytes(6396))
        s.measure(bytes([128, 0, 148, 129]) + bytes(6396))
        self.assertEqual(s.cells, [3, 3])
        self.assertEqual(s.overlap, [2])
        self.assertEqual(s.changes, [2, 1])

    def test_steps_axes_missing_cells_and_reset(self):
        binary = os.path.join(os.environ.get("CARGO_TARGET_DIR", "target"),
                              "release/examples/cloud_map")
        # Same XY cell sees both floor and raised surface. Next frame drops it.
        first = check.xyz(cloud((.42, .1, -.20), (.42, .1, -.1), (.42, -.1, -.2)))
        second = check.xyz(cloud((.42, -.1, -.2)))
        raw = subprocess.check_output([binary], input=check.packet(first)+check.packet(second))
        self.assertEqual(len(raw), 12800)
        self.assertEqual(raw[50*80+42], 118)
        self.assertEqual(raw[50*80+37], 108)
        self.assertEqual(raw[6400+50*80+42], 0)
        self.assertEqual(raw[0], 0)
        for data in [struct.pack("<I", 65537), check.packet(first)[:-1]]:
            self.assertNotEqual(subprocess.run([binary], input=data, capture_output=True).returncode, 0)


if __name__ == "__main__":
    unittest.main()
