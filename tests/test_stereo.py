"""Offline geometry and confidence tests. Requires NumPy and OpenCV."""
import unittest
import numpy as np
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from stereo_replay import consistency, fit_vertical, matcher, rectify_map


class Stereo(unittest.TestCase):
    def test_constant_disparity_and_occlusions(self):
        image = np.random.RandomState(9).randint(0, 256, (200, 232)).astype('uint8')
        other = np.zeros_like(image)
        other[:, :-8] = image[:, 8:]
        for mode in ('bm', 'sgbm'):
            run = matcher(mode, 16)
            d = run(image, other)
            self.assertTrue(np.all(d[:, :8] == 0))
            core = d[20:-20, 32:-32]
            self.assertGreater(np.mean(np.abs(core-8.) < .25), .98)
            self.assertFalse(run(image*0, image*0).any())

    def test_bidirectional(self):
        a = np.array([[16, 16, -16, 32, 0, 16]], np.int16)
        b = np.array([[16, 80, 16, 16, 16, 16]], np.int16)
        np.testing.assert_array_equal(consistency(a, b), [[0, 1, 0, 0, 0, 1]])

    def test_vertical_fit_rejects_outliers(self):
        xy = np.random.RandomState(0).uniform(-1, 1, (100, 2))
        dy = 1.1 + .3*xy[:, 0] + .7*xy[:, 1]**2
        dy[:10] = 15
        np.testing.assert_allclose(fit_vertical(xy, dy), [1.1, .3, 0, 0, 0, .7], atol=1e-5)
        with self.assertRaises(ValueError):
            fit_vertical(xy[:5], dy[:5])

    def test_pipeline_and_depth(self):
        from stereo_replay import pipeline, depth_metres
        d = np.array([0, 1, 5, 10, 30, np.nan], np.float32)
        z = depth_metres(d, 100, .025)
        np.testing.assert_array_equal(z, [0, 0, .5, .25, 0, 0])
        self.assertRaises(ValueError, depth_metres, d, 100, -1.)
        result = list(pipeline(range(7), lambda x: (x, x), lambda a, b: a+b))
        self.assertEqual([x for x, elapsed in result], list(range(0, 14, 2)))
        self.assertEqual(list(pipeline([], None, None)), [])

    def test_camera_relative_xyz(self):
        from stereo_replay import xyz_payload
        z = np.array([[.4, 0, 0], [0, .6, 0], [0, 0, .8]], np.float32)
        raw = xyz_payload(z, 4)
        self.assertEqual(int.from_bytes(raw[:4], 'little'), 3)
        np.testing.assert_allclose(np.frombuffer(raw[4:], '<f4').reshape(-1, 3),
                                   [[.4, .1, .1], [.6, 0, 0], [.8, -.2, -.2]])
        with self.assertRaises(ValueError):
            xyz_payload(z*0, 4)

    def test_pinhole_identity(self):
        k = np.array([[5., 0, 4], [0, 5., 3], [0, 0, 1]])
        u, v = rectify_map((k, np.zeros(4), 0., np.eye(3)), 9, 7, 5., 1, None)
        y, x = np.indices((7, 9))
        np.testing.assert_allclose(u, x, atol=1e-5)
        np.testing.assert_allclose(v, y, atol=1e-5)
        self.assertRaises(ValueError, rectify_map, (k, np.zeros(4), 0., np.eye(3)), 9, 7, 0, 1, None)


if __name__ == '__main__':
    unittest.main()
