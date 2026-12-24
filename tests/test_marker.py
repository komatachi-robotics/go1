"""The marker finder against independent sources: marker from OpenCV, calibration file from make_maps.py, JPEG from OpenCV."""
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "cameras"))
import make_maps  # noqa: E402

AHEAD, AT, SIZE = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]]), np.array([.28, .01, .1]), .36
LENS = (np.array([[430., 0, 470], [0, 432, 380], [0, 0, 1]]), np.array([-.1, .02, .001, -.001]), 1.1, make_maps.turn([.01, -.02, .015]))


def picture(number, x, y, heading):
    """464 x 400 picture of a marker at x, y, m, in the trunk frame. Drawn point by point."""
    code = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), number, 6)
    a, b = np.meshgrid((np.arange(1600) + .5) / 200 - 1, (np.arange(1600) + .5) / 200 - 1)  # cells, with a white edge
    white = np.pad(code, 1, constant_values=255)[(b + 1).astype(int), (a + 1).astype(int)]
    left, up = (.5 - a / 6) * SIZE, (.5 - b / 6) * SIZE
    p = np.stack([x - np.sin(heading) * left, y + np.cos(heading) * left, up + .1], -1) - AT
    p = p @ AHEAD
    u, v = make_maps.project(LENS, p[..., 0] / p[..., 2], p[..., 1] / p[..., 2], np.zeros(3), 0.)
    i = (np.round(v) // 2 * 464 + np.round(u) // 2).astype(int).ravel()
    n = np.bincount(i, minlength=464 * 400)
    img = np.where(n > 0, np.bincount(i, white.ravel() * .6 + 40, 464 * 400) / np.maximum(n, 1), 110).reshape(400, 464)
    return cv2.imencode(".jpg", cv2.GaussianBlur(img, (0, 0), .6).astype(np.uint8))[1].tobytes()


class Marker(unittest.TestCase):
    def test_number_place_and_heading(self):
        with tempfile.TemporaryDirectory() as tmp:
            lens, jpeg = Path(tmp) / "lens.map", Path(tmp) / "face.jpg"
            make_maps.write_map(lens, 1, (LENS, LENS), 5.5, np.zeros(3), 0., AHEAD, AT)
            for number, x, y, heading in ((7, 1.3, .2, .3), (0, 1.8, -.4, -.3), (49, 1., .1, 0.)):
                jpeg.write_bytes(picture(number, x, y, heading))
                out = subprocess.run([ROOT / "target/release/examples/find", lens, jpeg], capture_output=True, text=True, check=True).stdout.split()
                self.assertEqual(int(out[0]), number)
                self.assertLess(np.hypot(float(out[1]) - x, float(out[2]) - y), .025)
                self.assertLess(abs(float(out[4]) - np.degrees(heading)), 6)  # one look; go1d takes the middle of nine


if __name__ == "__main__":
    unittest.main()
