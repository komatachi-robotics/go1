"""Worlds for the simulated robot. SIM_WORLD=field: a trench, a wall and rubble between the start and x = 6 m.

SIM_WORLD=delivery: 12 m of uneven ground with craters, blocks and an open trench that is filled with rubble in one place.
SIM_SEED=1, 2, 3 ... gives another layout. The start and the station at x = 12 m are level.
A board with a marker stands 1 m behind the station. SIM_STATION=12,0,0: where the station really is, m, and its heading,
degrees. SIM_MARKER=7: the number on the board; empty: no board.
SIM_WORLD=yard: a trench ahead and a wall on the left.
SIM_WORLD=stand: the body is fixed 0.5 m above the floor and the legs hang.
python sim/world.py 200: the heights of 200 such layouts for the fast test of the way finding (explore.rs).
SIM_LOAD=2 puts 2 kg on the back of the robot.
"""
import os
import sys

import mujoco
import numpy as np

# x from, x to, y from, y to, top. The trench is the hole between the first pieces: 0.6 m wide, 0.6 m deep.
FIELD = [(-4, 1.8, -6, 6, 0), (1.8, 2.4, 1, 6, 0), (2.4, 12, -6, 6, 0), (1.8, 2.4, -6, 1, -.6),
         (3.9, 4.1, -.3, 6, .5)] + [(4.6 + .3 * i, 4.9 + .3 * i, -2 + .5 * j, -1.5 + .5 * j, .01 + .01 * ((3 * i + 5 * j) % 4)) for i in range(3) for j in range(8)]


# A trench across the whole way, 0.6 m deep, and a wall on the left.
YARD = [(-6, 1.8, -6, 6, 0), (2.4, 12, -6, 6, 0), (1.8, 2.4, -6, 6, -.6), (-3, 1.5, 1.6, 1.8, .5)]


CELL, X0, Y0, NX, NY, LOW, HIGH = .05, -3., -5., 361, 201, -.7, .3


def delivery(seed):
    """Height of the ground, m, one row per y. And blocks: x, y, half length, half width, height, angle."""
    rng = np.random.default_rng(seed)
    x, y = np.meshgrid(X0 + CELL * np.arange(NX), Y0 + CELL * np.arange(NY))
    h = np.zeros_like(x)
    for wave in (.4, .8, 1.6):  # uneven ground
        a, p, q = rng.uniform(0, 2 * np.pi, (3, 6))
        h += .006 * sum(np.sin(2 * np.pi / wave * (x * np.cos(k) + y * np.sin(k)) + u) * np.cos(v) for k, u, v in zip(a, p, q))
    h = np.clip(h, -.04, .04)
    trench = rng.uniform(5.5, 6.5)
    for k in range(9):  # craters with a rim; the shallow ones can be walked through
        cx = rng.uniform(1.6, trench - 1.2) if k % 2 else rng.uniform(trench + 1.8, 10.6)
        cy, r, deep = rng.uniform(-2.2, 2.2), rng.uniform(.45, .8), rng.choice([.08, .14, .35])
        d = np.hypot(x - cx, y - cy) / r
        h += np.where(d < 1, -deep * np.cos(d * np.pi / 2) ** 2, 0) + .03 * np.exp(-((d - 1.1) / .15) ** 2)
    near = np.minimum(np.hypot(x, y), np.hypot(x - 12, y))
    h *= np.clip((near - .7) / .5, 0, 1)
    middle = rng.choice([-1, 1]) * rng.uniform(.6, 1.6)
    inside = np.abs(x - trench) < .3
    filled = np.abs(y - middle) < .75
    h[inside & ~filled] = -.6
    h[inside & filled] = (-.03 + rng.uniform(-.02, .02, h.shape))[inside & filled]
    blocks = [(rng.uniform(1.8, trench - 1) if k % 2 else rng.uniform(trench + 1.5, 10.5), rng.uniform(-2.5, 2.5), *rng.uniform(.1, .35, 2), rng.uniform(.2, .5), rng.uniform(0, 3)) for k in range(7)]
    h[0, 0], h[0, 1] = LOW, HIGH  # MuJoCo stretches the lowest and highest cell to 0 and 1
    return h, blocks


# Front camera, left eye: place in the trunk frame, m, and the angle that sim/face.py draws, degrees.
FACE, FACE_FOV = (.28, .012, .05), 110
MARKER, CELLS = .36, 6  # outer side of the black square, m, as in crates/go1-marker


def station():
    """Where the station really is: x, y, heading."""
    x, y, turn = (float(v) for v in os.environ.get("SIM_STATION", "12,0,0").split(","))
    return x, y, np.radians(turn)


def board(s, number):
    """A white board with an ArUco marker, 1 m from the station, upright."""
    import cv2
    x, y, turn = station()
    ahead, left, middle = np.array([np.cos(turn), np.sin(turn), 0]), np.array([-np.sin(turn), np.cos(turn), 0]), np.array([x, y, .35])
    quat = [np.cos(turn / 2), 0, 0, np.sin(turn / 2)]
    s.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[.01, .25, .25], pos=middle + 1.01 * ahead, quat=quat, rgba=[.9, .9, .9, 1])
    s.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[.01, .03, .05], pos=middle + 1.02 * ahead - [0, 0, .3], quat=quat, rgba=[.4, .3, .2, 1])
    a = MARKER / CELLS
    for (row, column), white in np.ndenumerate(cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), number, CELLS)):
        if not white:
            s.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[.0005, a / 2, a / 2], contype=0, conaffinity=0, group=2, rgba=[.05, .05, .05, 1], quat=quat,
                                 pos=middle + .9995 * ahead + left * (MARKER / 2 - (column + .5) * a) + [0, 0, MARKER / 2 - (row + .5) * a])


def load(scene):
    s = mujoco.MjSpec.from_file(str(scene))
    s.body("trunk").add_camera(name="face", pos=FACE, quat=[.5, .5, -.5, -.5], fovy=FACE_FOV)
    kg = float(os.environ.get("SIM_LOAD", "0"))
    if kg:
        # A body of its own: the trunk has a fixed mass in the model, and MuJoCo ignores the mass of geoms added to it.
        s.body("trunk").add_body(name="load", pos=[0, 0, .1]).add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[.1, .06, .04], mass=kg, contype=0, conaffinity=0, group=2, rgba=[.2, .5, .3, 1], name="load")
    name = os.environ.get("SIM_WORLD", "")
    if name in ("field", "yard"):
        s.geom("floor").pos = [0, 0, -.6]
        for x0, x1, y0, y1, top in FIELD if name == "field" else YARD:
            low = -.7 if top <= 0 else 0
            s.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[(x1 - x0) / 2, (y1 - y0) / 2, (top - low) / 2],
                                 pos=[(x0 + x1) / 2, (y0 + y1) / 2, (top + low) / 2], rgba=[.55, .5, .42, 1] if top <= 0 else [.45, .4, .36, 1])
    elif name == "delivery":
        h, blocks = delivery(int(os.environ.get("SIM_SEED", "1")))
        s.delete(s.geom("floor"))
        size = [CELL * (NX - 1) / 2, CELL * (NY - 1) / 2, HIGH - LOW, .2]
        s.add_hfield(name="ground", nrow=NY, ncol=NX, size=size, userdata=((h - LOW) / (HIGH - LOW)).clip(0, 1).ravel().tolist())
        s.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_HFIELD, hfieldname="ground", pos=[X0 + size[0], Y0 + size[1], LOW], rgba=[.52, .47, .38, 1])
        for x, y, a, b, top, turn in blocks:
            s.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[a, b, (top + .3) / 2], pos=[x, y, (top - .3) / 2],
                                 quat=[np.cos(turn / 2), 0, 0, np.sin(turn / 2)], rgba=[.42, .4, .38, 1])
        for x, y, colour in ((0, 0, [.2, .45, .6, 1]), (*station()[:2], [.2, .6, .35, 1])):  # start and station, only drawn
            s.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[.45, .004, 0], pos=[x, y, .008], contype=0, conaffinity=0, group=2, rgba=colour)
        if number := os.environ.get("SIM_MARKER", "7"):
            board(s, int(number))
    elif name == "stand":
        s.body("trunk").pos = [0, 0, .5]
        s.add_equality(type=mujoco.mjtEq.mjEQ_WELD, objtype=mujoco.mjtObj.mjOBJ_BODY, name1="trunk", name2="world", solref=[.005, 1], solimp=[.99, .999, .001, .5, 2])
    elif name:
        raise SystemExit(f"no world {name}")
    return s.compile()


if __name__ == "__main__":
    x, y = np.meshgrid(X0 + CELL * np.arange(NX), Y0 + CELL * np.arange(NY))
    for seed in range(1, int(sys.argv[1]) + 1):
        h, blocks = delivery(seed)
        for bx, by, a, b, top, turn in blocks:
            u, v = (x - bx) * np.cos(turn) + (y - by) * np.sin(turn), (y - by) * np.cos(turn) - (x - bx) * np.sin(turn)
            h[(abs(u) < a) & (abs(v) < b)] = top
        h[0, 1] = 0
        sys.stdout.buffer.write(h.astype("<f4").tobytes())
