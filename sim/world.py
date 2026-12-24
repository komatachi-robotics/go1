"""Worlds for the simulated robot. SIM_WORLD=field: a trench, a wall and rubble between the start and x = 6 m.

SIM_WORLD=yard: a trench ahead and a wall on the left.
SIM_WORLD=stand: the body is fixed 0.5 m above the floor and the legs hang.
SIM_LOAD=2 puts 2 kg on the back of the robot.
"""
import os

import mujoco

# x from, x to, y from, y to, top. The trench is the hole between the first pieces: 0.6 m wide, 0.6 m deep.
FIELD = [(-4, 1.8, -6, 6, 0), (1.8, 2.4, 1, 6, 0), (2.4, 12, -6, 6, 0), (1.8, 2.4, -6, 1, -.6),
         (3.9, 4.1, -.3, 6, .5)] + [(4.6 + .3 * i, 4.9 + .3 * i, -2 + .5 * j, -1.5 + .5 * j, .01 + .01 * ((3 * i + 5 * j) % 4)) for i in range(3) for j in range(8)]


# A trench across the whole way, 0.6 m deep, and a wall on the left.
YARD = [(-6, 1.8, -6, 6, 0), (2.4, 12, -6, 6, 0), (1.8, 2.4, -6, 6, -.6), (-3, 1.5, 1.6, 1.8, .5)]


def load(scene):
    s = mujoco.MjSpec.from_file(str(scene))
    kg = float(os.environ.get("SIM_LOAD", "0"))
    if kg:
        s.body("trunk").add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[.1, .06, .04], pos=[0, 0, .1], mass=kg, contype=0, conaffinity=0, group=2, rgba=[.2, .5, .3, 1])
    name = os.environ.get("SIM_WORLD", "")
    if name in ("field", "yard"):
        s.geom("floor").pos = [0, 0, -.6]
        for x0, x1, y0, y1, top in FIELD if name == "field" else YARD:
            low = -.7 if top <= 0 else 0
            s.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[(x1 - x0) / 2, (y1 - y0) / 2, (top - low) / 2],
                                 pos=[(x0 + x1) / 2, (y0 + y1) / 2, (top + low) / 2], rgba=[.55, .5, .42, 1] if top <= 0 else [.45, .4, .36, 1])
    elif name == "stand":
        s.body("trunk").pos = [0, 0, .5]
        s.add_equality(type=mujoco.mjtEq.mjEQ_WELD, objtype=mujoco.mjtObj.mjOBJ_BODY, name1="trunk", name2="world", solref=[.005, 1], solimp=[.99, .999, .001, .5, 2])
    elif name:
        raise SystemExit(f"no world {name}")
    return s.compile()
