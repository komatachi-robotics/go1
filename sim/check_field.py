"""Delivery over a field with a trench, a wall and rubble, in simulation. With 2 kg on the back, there and back.

  MENAGERIE=.../unitree_go1 python sim/check_field.py [kg]

The robot sees only what its simulated stereo camera sees. World and camera: world.py and eyes.py.
"""
import csv
import json
import math
import subprocess
import sys
import time

from stack import BIN, Stack

GOAL = (6, 0)


def main():
    kg = float(sys.argv[1]) if len(sys.argv) > 1 else 2
    s = Stack(180, port=18940, world="field", load=kg, eyes=True)

    def ctl(*args):
        r = subprocess.run([BIN / "go1ctl", *map(str, args)], env=s.env, capture_output=True, text=True, timeout=10)
        if r.returncode:
            raise SystemExit(f"go1ctl {args}: {r.stdout} {r.stderr}")
        return json.loads(r.stdout)

    def path():
        with open(s.log) as f:
            return [(float(r["x"]), float(r["y"]), float(r["z"])) for r in list(csv.DictReader(f))[:-1]]

    def wait(test, secs, what):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            state = ctl("state")
            if test(state):
                return state
            if state.get("phase") == "stopped":
                break
            time.sleep(.2)
        raise SystemExit(f"no {what} at {path()[-1]}: {state}\n{s.text('policy')}{s.text('api')}{s.text('eyes')}")

    try:
        ctl("stand"); wait(lambda v: v["phase"] == "standing" and v["mission"]["sees"], 8, "stand")
        time.sleep(1)
        for name, order, goal in (("out", ("goto", *GOAL), GOAL), ("return", ("return",), (0, 0))):
            start, k = time.monotonic(), len(path())
            ctl(*order)
            v = wait(lambda v: v["mission"]["state"] not in ("going", "returning"), 75, "end of the mission")
            way = path()[k:]
            x, y, _ = way[-1]
            print(f"{name:7s} {v['mission']['state']}: {sum(math.dist(a[:2], b[:2]) for a, b in zip(way, way[1:])):.1f} m in {time.monotonic() - start:.0f} s, "
                  f"now at ({x:.2f}, {y:.2f}), {math.dist((x, y), goal) * 100:.0f} cm from the target; lowest body {min(p[2] for p in way) * 100:.0f} cm", flush=True)
            print("        way:", " ".join(f"({a:.1f},{b:.1f})" for a, b, _ in way[::100]), flush=True)
            assert v["mission"]["state"] == "arrived", v["mission"]
            assert math.dist((x, y), goal) < .6, "too far from the target"
            wait(lambda v: v["phase"] == "standing", 5, "stand")
        print("field passed")
    finally:
        s.close()


if __name__ == "__main__":
    main()
