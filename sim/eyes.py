"""Simulated front stereo camera: ground points for go1d, 10 times per second. A separate process.

  python sim/eyes.py scene.xml <udp port of poses> <udp port of go1d's map>

Range and noise are those of a 25 mm baseline: 0.25 to 2 m, error 2 % of the distance squared.
"""
import os
import socket
import struct
import sys
import time

import mujoco
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import world  # noqa: E402

AT, DOWN = np.array([.27, 0, .05]), np.radians(25)
NEAR, FAR, NOISE = .25, 2., .02

os.nice(5)
m = world.load(sys.argv[1])
d = mujoco.MjData(m)
u, v = np.meshgrid(np.tan(np.radians(np.linspace(-45, 45, 64))), np.tan(np.radians(np.linspace(-30, 30, 100))))
rays = np.stack([np.ones_like(u), -u, -v], -1).reshape(-1, 3)
rays /= np.linalg.norm(rays, axis=1)[:, None]
c, s = np.cos(DOWN), np.sin(DOWN)
rays = rays @ np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])  # camera looks down by DOWN
only_ground = np.array([1, 0, 0, 0, 0, 0], np.uint8)
rng, number = np.random.default_rng(1), 0
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("127.0.0.1", int(sys.argv[2])))
out = ("127.0.0.1", int(sys.argv[3]))
due = 0.
print("ready", flush=True)
while True:
    b = sock.recv(1024)
    if time.monotonic() < due:
        continue
    due = time.monotonic() + .095
    d.qpos[:] = np.frombuffer(b)
    mujoco.mj_kinematics(m, d)
    r = np.empty(9)
    mujoco.mju_quat2Mat(r, d.qpos[3:7])
    r = r.reshape(3, 3)
    hit, geom = np.empty(len(rays)), np.empty(len(rays), np.int32)
    mujoco.mj_multiRay(m, d, d.qpos[:3] + r @ AT, (rays @ r.T).ravel(), only_ground, 1, -1, geom, hit, None, len(rays), FAR)
    ok = (hit > NEAR) & (hit < FAR)
    far = hit[ok] + rng.normal(size=ok.sum()) * NOISE * hit[ok] ** 2
    p = np.round((AT + rays[ok] * far[:, None]) * 1000).astype("<i2")
    for i in range(0, len(p), 230):
        if len(p[i:i + 230]) > 0:
            number += 1
            sock.sendto(b"G1PT" + struct.pack("<I", number) + p[i:i + 230].tobytes(), out)
