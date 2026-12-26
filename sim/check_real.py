"""The first walk on the floor, in simulation, with a robot that is not perfect.

  MENAGERIE=.../unitree_go1 python sim/check_real.py [models/wtw.bin] [case ...]

The real go1d, go1-policy and go1-core stand up, walk slowly in each direction, turn and lie down. Each case makes the
simulated robot differ from the model in one way (SIM_REAL in sim_mcu.py), the last ones in many ways at once.
"""
import csv
import json
import math
import os
import subprocess
import sys
import time

CASES = {
    "perfect": "",
    "late": "delay=16",
    "weak": "strength=0.8",
    "stiff joints": "loss=0.6,damping=0.5",
    "slippery": "floor=0.35",
    "carpet": "floor=1.3",
    "wrong sensors": "tilt=2,zero=0.04",
    "noise": "noise=1",
    "heavy at the back": "shift=0.03",
    "heavy": "mass=3",  # as the torques of the standing robot say, 2026-12-26
    "all": "mass=3,delay=10,strength=0.88,loss=0.4,damping=0.3,floor=0.6,tilt=1.5,zero=0.03,noise=1,shift=0.02",
    "all, slippery": "mass=3,delay=10,strength=0.88,loss=0.4,damping=0.3,floor=0.4,tilt=-1.5,zero=0.03,noise=1,shift=-0.02",
}
# forward, left, turn, seconds
STEPS = [(.2, 0, 0, 3), (-.2, 0, 0, 3), (0, .15, 0, 3), (0, 0, .4, 3), (.4, 0, 0, 3)]


def one(name, port):
    from stack import BIN, Stack
    s = Stack(60, port=port)

    def ctl(*args):
        return json.loads(subprocess.run([BIN / "go1ctl", *map(str, args)], env=s.env, capture_output=True, text=True, timeout=10).stdout or "{}")

    def wait(phase, secs):
        end = time.monotonic() + secs
        while (v := ctl("state")).get("phase") not in (phase, "stopped") and time.monotonic() < end:
            time.sleep(.05)
        return v.get("phase") == phase, v.get("fault")

    def rows():
        with open(s.log) as f:
            return [[float(x) for x in r] for r in list(csv.reader(f))[1:-1]]
    try:
        ctl("stand")
        done, fault = wait("standing", 8)
        out = [name]
        if done:
            time.sleep(2)
        for vx, vy, turn, secs in STEPS if done else []:
            a = rows()[-1]
            ctl("move", vx, vy, turn, secs)
            time.sleep(secs + .3)
            done, fault = wait("standing", 4)
            b = rows()[-1]
            if not done:
                break
            c, d, (dx, dy) = math.cos(a[6]), math.sin(a[6]), (b[1] - a[1], b[2] - a[2])
            moved = (dx * c + dy * d, dy * c - dx * d, math.remainder(b[6] - a[6], 2 * math.pi))
            k = [vx, vy, turn].index(max((vx, vy, turn), key=abs))
            out.append(f"{100 * moved[k] / ((vx, vy, turn)[k] * secs):.0f}")
        tilt = max(math.degrees(max(abs(r[4]), abs(r[5]))) for r in rows())
        if done:
            ctl("lie-down")
            done, fault = wait("passive", 8)
        print("\t".join([*out, *["-"] * (len(STEPS) + 1 - len(out)), f"{tilt:.0f}", "ok" if done else f"FAILED: {fault}"]), flush=True)
        return done
    finally:
        s.close()


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "--one":
        sys.exit(not one(sys.argv[2], int(sys.argv[3])))
    env = dict(os.environ)
    names = [a for a in sys.argv[1:] if not a.endswith(".bin")] or list(CASES)
    for policy in [a for a in sys.argv[1:] if a.endswith(".bin")]:
        env["GO1_POLICY"] = policy
    print("percent of the ordered way: forward 0.2, back 0.2, left 0.15 m/s, turn 0.4 rad/s, forward 0.4; largest tilt, degrees", flush=True)
    todo, running, bad, port = names, [], [], int(os.environ.get("PORT", 19700))
    while todo or running:
        while todo and len(running) < 3:
            name = todo.pop(0)
            running.append((name, subprocess.Popen([sys.executable, __file__, "--one", name, str(port)], env={**env, "SIM_REAL": CASES[name]})))
            port += 20
        time.sleep(.2)
        for item in [r for r in running if r[1].poll() is not None]:
            running.remove(item)
            bad += [item[0]] * bool(item[1].returncode)
    if bad:
        raise SystemExit("failed: " + ", ".join(bad))
    print("walk with a robot that is not perfect passed")


if __name__ == "__main__":
    main()
