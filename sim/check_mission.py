"""Mission in simulation: go to a point, go on, come back the same way. Nobody drives.

  MENAGERIE=.../unitree_go1 python sim/check_mission.py

After each order this program only watches, so the mission does not depend on a link. Compares the position
that the robot computes from its legs with the true position in the simulator.
"""
import csv
import json
import math
import subprocess
import time

from stack import BIN, Stack


def main():
    s = Stack(150, port=18920)

    def ctl(*args):
        r = subprocess.run([BIN / "go1ctl", *map(str, args)], env=s.env, capture_output=True, text=True, timeout=10)
        if r.returncode:
            raise SystemExit(f"go1ctl {args}: {r.stdout} {r.stderr}")
        return json.loads(r.stdout)

    def true():
        with open(s.log) as f:
            r = list(csv.DictReader(f))[-2]
        return float(r["x"]), float(r["y"]), float(r["yaw"])

    def wait(test, secs, what):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            state = ctl("state")
            if test(state):
                return state
            if state.get("phase") == "stopped":
                break
            time.sleep(.2)
        raise SystemExit(f"no {what}: {state}\n{s.text('policy')}")

    try:
        x0, y0, a = true()
        ctl("stand"); wait(lambda v: v["phase"] == "standing", 8, "stand")
        for name, order, target in (("out", ("goto", 3, 1), (3, 1)), ("further", ("goto", 3.5, -1, .4), (3.5, -1)), ("return", ("return",), (0, 0))):
            start = time.monotonic()
            way = ctl(*order)["metres"]
            v = wait(lambda v: v["mission"]["state"] not in ("going", "returning"), 60, "end of the mission")
            took = time.monotonic() - start
            assert v["mission"]["state"] == "arrived", v["mission"]
            v = wait(lambda v: v["phase"] == "standing", 5, "stand")
            x, y, _ = true()
            dx, dy = x - x0, y - y0
            x, y = math.cos(a) * dx + math.sin(a) * dy, math.cos(a) * dy - math.sin(a) * dx
            miss = math.hypot(x - target[0], y - target[1])
            drift = math.hypot(x - v["pose"]["x"], y - v["pose"]["y"])
            print(f"{name:8s} {way:5.2f} m in {took:4.1f} s: true position ({x:.2f}, {y:.2f}), {miss*100:.0f} cm from the target, "
                  f"odometry says ({v['pose']['x']:.2f}, {v['pose']['y']:.2f}), {drift*100:.0f} cm wrong", flush=True)
            assert miss < .35, "too far from the target"
        ctl("lie-down"); wait(lambda v: v["phase"] == "passive", 8, "lie down")
        print("mission passed")
    finally:
        s.close()


if __name__ == "__main__":
    main()
