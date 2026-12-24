"""Film of a recorded delivery: the robot from behind, the way from above, and the measured numbers.

  MENAGERIE=.../unitree_go1 python sim/delivery_film.py ~/go1/runs/delivery/layout1.npz film.mp4 [speed]

Drawn after the run from the recorded poses, so drawing cannot disturb it. Needs ffmpeg. speed 2: twice as fast.
"""
import json
import os
import subprocess
import sys

import cv2
import mujoco
import numpy as np

import world

W, H, FPS, SMALL = 1280, 720, 25, 440


def text(img, s, x, y, size=.6):
    (w, h), low = cv2.getTextSize(s, cv2.FONT_HERSHEY_SIMPLEX, size, 1)
    box = img[y - h - 6:y + low + 4, x - 8:x + w + 8]
    box[:] = box // 3
    cv2.putText(img, s, (x, y), cv2.FONT_HERSHEY_SIMPLEX, size, (255, 255, 255), 1, cv2.LINE_AA)


def main(path, out, speed=2.):
    os.nice(10)
    rec = np.load(path, allow_pickle=True)
    poses, events, report = rec["poses"], rec["events"], json.loads(str(rec["report"]))
    os.environ.update(SIM_WORLD="delivery", SIM_SEED=str(report["layout"]), SIM_LOAD=str(report["load_kg"]))
    m = world.load(os.environ["MENAGERIE"] + "/scene.xml")
    m.vis.global_.offwidth, m.vis.global_.offheight = W, H
    d = mujoco.MjData(m)
    big, small = mujoco.Renderer(m, H, W), mujoco.Renderer(m, SMALL // 2, SMALL)
    cam, top = mujoco.MjvCamera(), mujoco.MjvCamera()
    cam.distance, cam.elevation, cam.azimuth = 2.6, -24, 25
    top.lookat[:], top.distance, top.elevation, top.azimuth = [6, 0, 0], 9, -89, 90
    d.qpos[:3] = [0, 0, -5]
    mujoco.mj_forward(m, d); small.update_scene(d, top)
    plan = small.render()[:, :, ::-1].copy()
    # World metres to pixels of the picture from above.
    k = SMALL / 2 / (2 * top.distance * np.tan(np.radians(m.vis.global_.fovy / 2)))
    spot = lambda x, y: (int(SMALL / 2 + (x - 6) * k), int(SMALL / 4 - y * k))
    states = [(e[0], e[2]) for e in events]
    back = next((t for t, s in states if s == "returning"), 1e9)
    station = next((t for t, s in states if s == "arrived"), 1e9)
    first = next((t for t, s in states if s == "going"), poses[0, 0])
    f = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-",
                          "-c:v", "libx264", "-crf", "22", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out)], stdin=subprocess.PIPE)
    i = 0
    for t in np.arange(first - 2, poses[-1, 0], speed / FPS):
        while i + 1 < len(poses) and poses[i + 1, 0] <= t:
            i += 1
        d.qpos[:] = poses[i, 1:]
        m.geom("load").rgba[3] = float(t < station + 1)
        mujoco.mj_kinematics(m, d); mujoco.mj_camlight(m, d)
        cam.lookat += (1 - np.exp(-2 * speed / FPS)) * (d.qpos[:3] + [.3, 0, 0] - cam.lookat)
        big.update_scene(d, cam)
        img = big.render()[:, :, ::-1].copy()
        view = plan.copy()
        way = poses[:i + 1:5]
        for part, colour in ((way[way[:, 0] < back], (60, 200, 255)), (way[way[:, 0] >= back], (120, 230, 120))):
            if len(part) > 1:
                cv2.polylines(view, [np.array([spot(p[1], p[2]) for p in part])], False, colour, 2, cv2.LINE_AA)
        cv2.circle(view, spot(*d.qpos[:2]), 4, (255, 255, 255), -1, cv2.LINE_AA)
        img[16:16 + view.shape[0], W - SMALL - 16:W - 16] = view
        what = "Standing up" if t < first else "To the station, 2 kg" if t < station else "Handing over the load" if t < back else "Way back"
        text(img, what, 24, 44, .9)
        text(img, f"{max(0, t - first):.0f} s", 24, 78, .7)
        text(img, f"Komatachi go1, simulation, layout {report['layout']}, {speed:g}x speed. Way found by the robot's own camera.", 24, H - 22, .55)
        f.stdin.write(img.tobytes())
    f.stdin.close()
    if f.wait():
        raise SystemExit("ffmpeg failed")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], *map(float, sys.argv[3:]))
