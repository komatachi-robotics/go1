import os
from pathlib import Path
import subprocess
import sys
import unittest

import numpy as np
import terrain
import depth_audit

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
import range_audit
import live_compare
from bench_map import Frame


class Pipeline(unittest.TestCase):
    def test_live_raster_keeps_nearest_and_rejects_outside(self):
        points = np.array([[.78,.01,.0536], [.68,.01,.0536], [.31,.01,.0536],
                           [1.50,.01,.0536], [.78,1.,.0536], [.78,.01,-1.]])
        for order in (points, points[::-1]):
            z = live_compare.raster(order)
            self.assertEqual(z[100,116], 400)
            self.assertEqual(np.count_nonzero(z), 1)

    def test_range_filters(self):
        points = np.array([[.33, -.18, -.30], [.6, -.22, -.125], [.7, .3, 0]], dtype='<f4')
        for cam, value in [('face', .4253), ('left', .2174), ('right', .1374)]:
            self.assertAlmostEqual(range_audit.estimate(points, cam), value, places=6)
            self.assertIsNone(range_audit.estimate(points[:1], cam))

    def test_target_patch(self):
        z = np.zeros((200,232), dtype='<u2')
        z[10:20,10:15] = 550
        stats = depth_audit.audit(z.tobytes(), (10,10,10,10), 560)
        self.assertEqual(stats['coverage'], .5)
        self.assertEqual(stats['median_bias_mm'], -10)
        self.assertEqual(stats['p95_abs_error_mm'], 10)
        for roi in [(0,0,2,2), (-1,0,20,20), (10,10,223,20)]:
            self.assertRaises(ValueError, depth_audit.audit, z.tobytes(), roi, 560)
        self.assertRaises(ValueError, depth_audit.audit, z.tobytes(), (10,10,3,3), np.nan)

    def test_native_compatibility_and_rejection(self):
        root = Path(os.environ.get("CARGO_TARGET_DIR","target")) / "release/examples"
        rng = np.random.default_rng(42)
        msg = Frame.__new__(Frame)
        msg.header = msg.stamp = msg
        frames, packets = [], []
        for fraction in (.001,.02,.1,.25,.5,1.):
            for _ in range(10):
                z = rng.integers(200,1001,(200,232),dtype='<u2')
                z[rng.random(z.shape)>fraction] = 0
                msg.data = z.tobytes()
                frames.append(msg.data)
                packets.append(terrain.packet(msg, 1.))
        expected = subprocess.check_output([root/'cloud_map'], input=b''.join(packets))
        frames.append(bytes(92800))
        for bad in (1,199,1001,65535):
            z[-1,-1] = bad
            frames.append(z.tobytes())
        result = subprocess.check_output([root/'front_map'], input=b''.join(frames))
        self.assertEqual(result, expected + bytes(5*6400))
        incomplete = subprocess.run([root/'front_map'], input=frames[0][:-1], capture_output=True)
        self.assertNotEqual(incomplete.returncode, 0)
        self.assertEqual(incomplete.stdout,b'')


if __name__ == '__main__':
    unittest.main()
