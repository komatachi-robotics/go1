"""The obstacle stop, in simulation: the driver pushes on towards a trench, then towards a wall.

  MENAGERIE=.../unitree_go1 python sim/check_stop.py [speed m/s]
"""
import csv
import json
import subprocess
import sys
import time

from stack import BIN, Stack

TRENCH, WALL = 1.8, 1.6  # x and y of their near edges, sim/world.py


def main():
    speed = float(sys.argv[1]) if len(sys.argv) > 1 else .5
    s = Stack(60, port=18980, world="yard", eyes=True)

    def ctl(*args):
        r = subprocess.run([BIN / "go1ctl", *map(str, args)], env=s.env, capture_output=True, text=True, timeout=10)
        if r.returncode and "not standing yet" not in r.stdout:  # it just stops: the page pushes again too
            raise SystemExit(f"go1ctl {args}: {r.stdout} {r.stderr} {body()[-1]} {subprocess.run([BIN / 'go1ctl', 'state'], env=s.env, capture_output=True, text=True).stdout}\n{s.text('policy')}{s.text('core')}{s.text('api')}")
        return json.loads(r.stdout)

    def body():
        with open(s.log) as f:
            return [tuple(float(r[k]) for k in ("t", "x", "y", "z")) for r in list(csv.DictReader(f))[:-1]]

    def drive(secs, vx, yaw=0):
        """Push like the control page: a short order again and again. Returns the smallest distance reported."""
        end, near = time.monotonic() + secs, None
        while time.monotonic() < end:
            state = ctl("state")
            # Before an obstacle it changes from walking to standing still ("standing_up"): no orders in that second.
            assert state["phase"] in ("standing", "walking", "standing_up"), state
            if state["phase"] != "standing_up":
                ctl("move", vx, 0, yaw, .4)
            gap = state["mission"]["obstacle_m"]
            near = gap if near is None else near if gap is None else min(near, gap)
            time.sleep(.08)
        return near

    def turn(degrees):
        end = time.monotonic() + 8
        while time.monotonic() < end:
            error = degrees - ctl("state")["pose"]["yaw_deg"]
            if abs(error) < 4:
                return
            if ctl("state")["phase"] == "standing_up":
                continue
            ctl("move", 0, 0, max(-.6, min(.6, error / 30)), .3)
            time.sleep(.08)
        raise SystemExit("did not turn: turning must stay free")

    try:
        ctl("stand")
        end = time.monotonic() + 8
        while ctl("state")["phase"] != "standing" or not ctl("state")["mission"]["sees"]:
            assert time.monotonic() < end, "no stand"
            time.sleep(.1)
        time.sleep(1)
        k = len(body())
        near = drive(1.8 / speed + 12, speed)  # long: it must not forget the edge that it no longer sees
        rows = body()[k:]
        top = max((b[1] - a[1]) / (b[0] - a[0]) for a, b in zip(rows, rows[25:]))
        x = max(r[1] for r in rows)
        print(f"trench: top speed {top:.2f} of {speed} m/s, body centre stopped {TRENCH - x:.2f} m before the edge, reported way left {near}")
        assert top > .75 * speed, "slow on free ground"
        assert .33 < TRENCH - x < .75, "wrong place to stop"
        turn(90)
        k = len(body())
        near = drive(1.6 / speed + 4, speed)
        y = max(r[2] for r in body()[k:])
        print(f"wall:   body centre stopped {WALL - y:.2f} m before it, reported way left {near}")
        assert .33 < WALL - y < .75, "wrong place to stop"
        assert min(r[3] for r in body()[-200:]) > .22, "not standing"
        print("obstacle stop passed")
    finally:
        s.close()


if __name__ == "__main__":
    main()
