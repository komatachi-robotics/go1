"""Simulated front camera as go1-cam gives it: the fisheye picture of the left eye as JPEG over HTTP, GET /face.jpg.

  python sim/face.py scene.xml <port: UDP poses in, HTTP out> <calibration file to write>

464 x 400 pixels, 5 new pictures per second, each DELAY old when it arrives. The lens is made up, about as wide as the real
one. go1d reads its calibration from a file like that of `eye`. A separate process, so drawing never delays the motor board.
"""
from http.server import BaseHTTPRequestHandler, HTTPServer
import os
import socket
import sys
import threading
import time

import cv2
import mujoco
import numpy as np

sys.path[:0] = [os.path.dirname(os.path.abspath(__file__)), os.path.join(os.path.dirname(os.path.abspath(__file__)), "../cameras")]
import make_maps  # noqa: E402
import world  # noqa: E402

DELAY = float(os.environ.get("SIM_PICTURE_DELAY", "200")) / 1000
F, CX, CY = 480., 455., 360.  # one eye, 928 x 800; mirror parameter 1, no distortion: about 240 pixels per rad in the middle
AHEAD = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])  # camera to trunk

os.nice(5)
eye = (np.array([[F, 0, CX], [0, F, CY], [0, 0, 1]]), np.zeros(4), 1., np.eye(3))
make_maps.write_map(sys.argv[3], 1, (eye, eye), 5.5, np.zeros(3), 0., AHEAD, np.array(world.FACE))

m = world.load(sys.argv[1])
d = mujoco.MjData(m)
N = 1000  # a flat picture first, then bent
m.vis.global_.offwidth = m.vis.global_.offheight = N
draw = mujoco.Renderer(m, N, N)
v, u = np.indices((800, 928), np.float32)
u, v = (u - CX) / F, (v - CY) / F
z = 1 - u * u - v * v
flat = N / 2 / np.tan(np.radians(world.FACE_FOV / 2))
with np.errstate(divide="ignore", invalid="ignore"):
    bend = [np.where(z > .1, 2 * a / z * flat + (N - 1) / 2, -1).astype(np.float32) for a in (u, v)]
rng = np.random.default_rng(2)
port = int(sys.argv[2])
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("127.0.0.1", port))
new, pose = threading.Condition(), None


def listen():
    global pose
    while True:
        b = sock.recv(1024)
        with new:
            pose = time.monotonic(), b
            new.notify_all()


def picture(b):
    d.qpos[:] = np.frombuffer(b)
    mujoco.mj_kinematics(m, d); mujoco.mj_camlight(m, d)
    draw.update_scene(d, "face")
    raw = cv2.remap(draw.render()[:, :, ::-1], *bend, cv2.INTER_LINEAR, borderValue=(20, 10, 10))
    small = cv2.GaussianBlur(cv2.resize(raw, (464, 400), interpolation=cv2.INTER_AREA), (0, 0), .7)
    return cv2.imencode(".jpg", (small + rng.normal(size=small.shape) * 4).clip(0, 255).astype(np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()


class Cam(BaseHTTPRequestHandler):
    due = 0.

    def do_GET(self):
        time.sleep(max(0, Cam.due - time.monotonic()))
        with new:
            if self.path != "/face.jpg" or not new.wait(3):
                return self.send_error(503)
            taken, b = pose
        Cam.due = taken + .2
        jpeg = picture(b)
        time.sleep(max(0, taken + DELAY - time.monotonic()))
        self.send_response(200); self.send_header("Content-Type", "image/jpeg"); self.end_headers()
        self.wfile.write(jpeg)

    def log_message(self, *_):
        pass


picture(d.qpos.tobytes())  # the first one takes long
threading.Thread(target=listen, daemon=True).start()
server = HTTPServer(("127.0.0.1", port), Cam)
print("ready", flush=True)
server.serve_forever()
