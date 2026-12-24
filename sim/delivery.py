"""Delivery of a load over broken ground, in simulation: to the station 12 m away, hand over, back. Nobody drives.

  MENAGERIE=.../unitree_go1 python sim/delivery.py [layout ...]      writes a report and a recording for each layout

The robot knows only roughly where the station is, and the number of the marker there. It finds the way with its simulated
stereo camera and its own position estimate, and the exact place with the marker; the true position is only used for the
report. SIM_STATION and SIM_MARKER (world.py) move the station or change the marker, and the robot is not told.
SIM_SEARCH=0: the robot does not look around when it has not seen the marker on the way.
SIM_BASE_PORT: another port range, 19100 if not set. `delivery_film.py` makes a film of a recording.
"""
import csv
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import sys
import threading
import time

import numpy as np

import world
from stack import BIN, Stack

STATION, MARKER, HOLD = (12, 0), 7, 5  # what the robot is told
OUT = Path(os.environ.get("GO1_DEMO", Path.home() / "go1/runs/delivery"))


def run(seed, kg=2., port=19100):
    os.environ["SIM_SEED"] = str(seed)
    s = Stack(400, port=port, world="delivery", load=kg, eyes=True, poses=True, face=True)
    poses, events, t0 = [], [], time.monotonic()
    ear = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    ear.bind(("127.0.0.1", port + 8)); ear.settimeout(.5)

    def listen():
        while events is not None:
            try:
                poses.append((time.monotonic() - t0, *np.frombuffer(ear.recv(1024))))
            except socket.timeout:
                pass
            except OSError:
                return
    threading.Thread(target=listen, daemon=True).start()

    def ctl(*args):
        r = subprocess.run([BIN / "go1ctl", *map(str, args)], env=s.env, capture_output=True, text=True, timeout=10)
        return json.loads(r.stdout) if r.returncode == 0 else {}

    def true():
        with open(s.log) as f:
            return [{k: float(r[k]) for k in ("t", "x", "y", "z", "roll", "pitch", "yaw", "hits")} for r in list(csv.DictReader(f))[:-1]]

    def wait(test, secs):
        end, state = time.monotonic() + secs, {}
        while time.monotonic() < end:
            state = ctl("state")
            m, p = state.get("mission", {}), state.get("pose", {})
            events.append((time.monotonic() - t0, state.get("phase"), m.get("state"), p.get("x"), p.get("y"), m.get("left_m")))
            if test(state) or state.get("phase") == "stopped":
                return state
            time.sleep(.2)
        return state

    *place, heading = world.station()
    marker = os.environ.get("SIM_MARKER", str(MARKER)) == str(MARKER)
    report = {"layout": seed, "load_kg": kg, "station": [*place, round(math.degrees(heading), 1)], "marker": marker}
    try:
        ctl("stand"); wait(lambda v: v.get("phase") == "standing" and v["mission"]["sees"], 10); time.sleep(1)
        first = len(true())
        for name, order, goal in (("out", ("goto", *STATION, f"marker={MARKER}", *["search=on"] * (os.environ.get("SIM_SEARCH", "1") == "1")), place), ("back", ("return",), (0, 0))):
            start, k = time.monotonic(), len(true())
            ctl(*order)
            v = wait(lambda v: v.get("mission", {}).get("state") not in ("going", "returning"), 150)
            took = time.monotonic() - start
            v = wait(lambda v: v.get("phase") == "standing", 4)
            rows = true(); way = rows[k:]; end = (way[-1]["x"], way[-1]["y"])
            report[name] = dict(
                result=v["mission"]["state"] if v.get("phase") != "stopped" else f"stopped: {v.get('fault')}", seconds=round(took, 1),
                metres=round(sum(math.dist((a["x"], a["y"]), (b["x"], b["y"])) for a, b in zip(way, way[1:])), 2),
                miss_m=round(math.dist(end, goal), 2), at=[round(c, 2) for c in end],
                position_error_m=round(math.dist(end, (v["pose"]["x"], v["pose"]["y"])), 2),
                max_tilt_deg=round(math.degrees(max(max(abs(r["roll"]), abs(r["pitch"])) for r in way))))
            if name == "out":
                report[name]["heading_error_deg"] = round(math.degrees(math.remainder(way[-1]["yaw"] - heading, 2 * math.pi)), 1)
                report[name]["marker_place"] = (v["mission"].get("marker") or {}).get("place")
            print(f"layout {seed} {name}: {report[name]}", flush=True)
            if report[name]["result"] != "arrived":
                break
            if name == "out":
                s.drop_load(); time.sleep(HOLD)
        rows = true()
        report["body_contacts"] = int(rows[-1]["hits"] - rows[first]["hits"])
        report["passed"] = all(report.get(n, {}).get("result") == "arrived" and report[n]["miss_m"] < .65 for n in ("out", "back")) and report["body_contacts"] == 0
        if marker:
            report["passed"] &= report["out"]["miss_m"] <= .1 and abs(report["out"]["heading_error_deg"]) <= 5
        if not report["passed"]:
            print(s.text("policy")[-300:], s.text("api")[-300:], s.text("eyes")[-300:], s.text("face")[-300:])
            print("\n".join(l for l in s.text("board").splitlines() if l.startswith("touch") and int(l.split()[3]) > rows[first]["t"]))
    finally:
        s.close(); ear.close()
    OUT.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(OUT / f"layout{seed}.npz", poses=np.array(poses), events=np.array(events, dtype=object), report=json.dumps(report))
    print(json.dumps(report), flush=True)
    return report["passed"]


if __name__ == "__main__":
    layouts = [int(a) for a in sys.argv[1:]] or [1, 2, 3]
    good = [run(n, port=int(os.environ.get("SIM_BASE_PORT", 19100)) + 10 * n) for n in layouts]
    print("delivery passed" if all(good) else f"delivery: {sum(good)} of {len(good)}")
    sys.exit(not all(good))
