"""Picture of the simulated robot for the control page. A separate process, so drawing never delays the motor board.

  python sim/view.py scene.xml <udp port> <out.jpg>
"""
import os
import socket
import sys

import cv2
import mujoco
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import world  # noqa: E402

m = world.load(sys.argv[1])
d = mujoco.MjData(m)
draw = mujoco.Renderer(m, 360, 640)
cam = mujoco.MjvCamera()
cam.distance, cam.elevation, cam.azimuth = 1.8, -18, 140
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("127.0.0.1", int(sys.argv[2])))
print("ready", flush=True)
while True:
    b = sock.recv(1024)
    sock.setblocking(False)
    try:  # newest pose only
        while True:
            b = sock.recv(1024)
    except BlockingIOError:
        pass
    sock.setblocking(True)
    d.qpos[:] = np.frombuffer(b)
    mujoco.mj_kinematics(m, d); mujoco.mj_camlight(m, d)
    cam.lookat += .2 * (d.qpos[:3] - cam.lookat)
    draw.update_scene(d, cam)
    tmp = sys.argv[3] + ".tmp.jpg"
    cv2.imwrite(tmp, draw.render()[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 80])
    os.replace(tmp, sys.argv[3])
