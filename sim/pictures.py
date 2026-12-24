"""Pictures for the README, drawn from a recorded delivery (sim/delivery.py).

  MENAGERIE=.../unitree_go1 python sim/pictures.py ~/go1/runs/delivery/layout2.npz docs/pictures

Writes delivery.jpg (carrying the load), station.jpg (at the marker) and walk.gif. Needs ffmpeg for the film.
"""
import json
import os
import subprocess
import sys

import cv2
import mujoco
import numpy as np

import world


def main(path, out):
    os.nice(10)
    os.makedirs(out, exist_ok=True)
    rec = np.load(path, allow_pickle=True)
    poses, events, report = rec["poses"], rec["events"], json.loads(str(rec["report"]))
    os.environ.update(SIM_WORLD="delivery", SIM_SEED=str(report["layout"]), SIM_LOAD=str(report["load_kg"]))
    m = world.load(os.environ["MENAGERIE"] + "/scene.xml")
    m.vis.global_.offwidth, m.vis.global_.offheight = 1600, 720
    m.vis.quality.shadowsize, m.vis.quality.offsamples = 4096, 8
    # Daylight: a pale sky instead of the dark one of the model viewer.
    sky = next(i for i in range(m.ntex) if m.tex_type[i] == mujoco.mjtTexture.mjTEXTURE_SKYBOX)
    a, n = m.tex_adr[sky], m.tex_width[sky] * m.tex_height[sky] * m.tex_nchannel[sky]
    m.tex_data[a:a + n] = np.tile(np.uint8([214, 224, 232]), n // 3)
    d = mujoco.MjData(m)
    cam = mujoco.MjvCamera()
    big, small = mujoco.Renderer(m, 720, 1600), mujoco.Renderer(m, 360, 640)

    def draw(r, t, load=True):
        d.qpos[:] = poses[min(np.searchsorted(poses[:, 0], t), len(poses) - 1), 1:]
        m.geom("load").rgba[3] = float(load)
        mujoco.mj_kinematics(m, d); mujoco.mj_camlight(m, d)
        r.update_scene(d, cam)
        return r.render()[:, :, ::-1]

    def at(x):  # time when the robot first gets there
        return poses[np.argmax(poses[:, 1] > x), 0]

    def save(name, img):
        cv2.imwrite(f"{out}/{name}", img, [cv2.IMWRITE_JPEG_QUALITY, 86])

    cam.distance, cam.elevation, cam.azimuth = 1.9, -14, float(os.environ.get("TURN", 60))
    t = at(float(os.environ.get("AT", 5.5)))
    draw(big, t); cam.lookat[:] = d.qpos[:3] + [.35, 0, -.05]
    save("delivery.jpg", draw(big, t))
    t = next(e[0] for e in events if e[2] == "arrived")
    draw(big, t); cam.lookat[:] = d.qpos[:3] + [.35, 0, 0]
    cam.distance, cam.elevation, cam.azimuth = 2.0, -14, 40
    save("station.jpg", draw(big, t))
    cam.distance, cam.elevation, cam.azimuth = 2.0, -16, 60
    f = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", "640x360", "-r", "12", "-i", "-",
                          "-vf", "split[a][b];[a]palettegen=max_colors=64[p];[b][p]paletteuse=dither=none:diff_mode=rectangle", f"{out}/walk.gif"], stdin=subprocess.PIPE)
    start = at(float(os.environ.get("FROM", 4.6)))
    for i, t in enumerate(np.arange(start, start + 7, 1 / 12)):
        if i == 0: draw(small, t); cam.lookat[:] = d.qpos[:3]
        cam.lookat[:] += .12 * (d.qpos[:3] + [.3, 0, 0] - cam.lookat)
        f.stdin.write(draw(small, t).tobytes())
    f.stdin.close(); f.wait()


if __name__ == "__main__":
    main(*sys.argv[1:])
