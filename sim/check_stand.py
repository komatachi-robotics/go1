"""The first motor test, in simulation: the robot hangs on a stand, go1-core runs with --gentle.

  MENAGERIE=.../unitree_go1 python sim/check_stand.py

Moves to the standing pose in the air, folds the legs, and stops. Checks speed and pose, and that go1-core without
--gentle refuses hanging legs. The commands for the real robot are the same.
"""
import csv
import json
import subprocess
import time

from stack import BIN, Stack


def run(gentle):
    s = Stack(60, port=18980, world="stand", gentle=gentle)

    def ctl(*args):
        return json.loads(subprocess.run([BIN / "go1ctl", *args], env=s.env, capture_output=True, text=True, check=True).stdout)

    def wait(phase, secs):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            v = ctl("state")
            if v["phase"] in (phase, "stopped"):
                break
            time.sleep(.1)
        return v
    try:
        time.sleep(1)
        ctl("stand")
        v = wait("standing", 8)
        if not gentle:
            assert v["phase"] == "stopped" and v["core_fault"], v
            print("hanging legs are refused without --gentle:", v["fault"])
            return
        assert v["phase"] == "standing", (v, s.text("policy"))
        time.sleep(3)  # the slow legs arrive after the plan
        assert max(abs(a - b) for a, b in zip(joints(s), STAND)) < .15, joints(s)
        ctl("lie-down")
        v = wait("passive", 8)
        assert v["phase"] == "passive", (v, s.text("policy"))
        with open(s.log) as f:
            rows = [[float(x) for x in r[8:]] for r in list(csv.reader(f))[1:-1]]
        top = max(abs(b - a) / .02 for p, q in zip(rows, rows[5:]) for a, b in zip(p, q)) / 5
        print(f"gentle: standing pose, folded, released. Fastest joint {top:.2f} rad/s")
        print("stand test passed")
    finally:
        s.close()


STAND = [-.1, .8, -1.5, .1, .8, -1.5, -.1, 1., -1.5, .1, 1., -1.5]


def joints(s):
    with open(s.log) as f:
        return [float(x) for x in list(csv.reader(f))[-2][8:]]


if __name__ == "__main__":
    run(False)
    run(True)
