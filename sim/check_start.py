"""Our controller alone, as after power-on, in simulation: go1-start and the handheld remote, no computer.

  MENAGERIE=.../unitree_go1 python sim/check_start.py
"""
import json
import os
import subprocess
import sys
import time
import urllib.request

from check_remote import A, B, L2, Remote
from stack import BIN, Stack

START = 1 << 2


def empty(port):
    """An empty battery: one stop with the reason, no endless restart."""
    s = Stack(40, port=port, only_board=True)
    s.start("start", [BIN / "go1-start", "watch"], stdin=subprocess.DEVNULL)
    try:
        end, seen, last = time.monotonic() + 14, [], {}
        while time.monotonic() < end:
            try:
                with urllib.request.urlopen(f"http://{s.env['GO1_LISTEN']}/state", timeout=2) as f:
                    last = json.load(f)
                seen.append(last.get("phase"))
            except OSError:
                seen.append(None)
            time.sleep(.2)
        assert set(seen[25:]) == {"stopped"}, seen
        assert "battery is too low" in last["fault"], last
        print("empty battery passed: stops once and says why")
    finally:
        s.close()


def main(mode, port):
    s = Stack(60, port=port, only_board=True)
    s.start("start", [BIN / "go1-start", mode], stdin=subprocess.DEVNULL)
    r = Remote(port)

    def phase():
        try:
            with urllib.request.urlopen(f"http://{s.env['GO1_LISTEN']}/state", timeout=2) as f:
                return json.load(f).get("phase")
        except OSError:
            return "none"

    def wait(*names, secs=8):
        end = time.monotonic() + secs
        while (p := phase()) not in names:
            if time.monotonic() > end:
                raise SystemExit(f"{mode}: no {names}: {p}\n{s.text('start')}")
            time.sleep(.05)

    def stand():
        time.sleep(1.5)  # the board and the pose must be steady first
        r.press(L2, A)
        wait("standing")

    def runs(name):
        return subprocess.run(["pgrep", "-P", str(s.procs[-1].pid), "-x", name], stdout=subprocess.PIPE, text=True).stdout.split()
    try:
        wait("passive"); time.sleep(1)
        if mode == "watch":
            r.press(L2, A); time.sleep(3)
            assert phase() in ("passive", "stopped", "none"), phase()
            print("watch: the remote does not move the motors")
        else:
            s.push(0, 0, 1.2, 1.2, 0, 0)  # as when somebody lifts it
            wait("stopped"); wait("passive", secs=12); print("moved by hand before standing: ready again by itself")
            stand(); print("stands")
            r.press(L2, B); wait("stopped", secs=1); time.sleep(4)
            assert phase() == "stopped", "it must wait for a person"
            t = time.monotonic(); r.press(L2, START); wait("none"); wait("passive", secs=12)
            print(f"stopped by the remote, ready again {time.monotonic() - t:.0f} s after L2 + Start")
            stand()
            subprocess.run(["kill", "-9", *runs("go1-policy")], check=True)
            wait("none", "stopped"); wait("passive", secs=15); stand(); print("the walking program died: started again, stands")
        s.procs[-1].terminate(); s.procs[-1].wait(timeout=6)
        assert phase() == "none" and not subprocess.run(["pgrep", "-f", f"{BIN}/go1-start {mode}"], stdout=subprocess.PIPE).stdout
        print(f"{mode} passed")
    finally:
        r.on = False
        s.close()


if __name__ == "__main__":
    if len(sys.argv) > 1:
        (empty(int(sys.argv[2])) if sys.argv[1] == "empty" else main(sys.argv[1], int(sys.argv[2])))
    else:  # all at once
        both = [subprocess.Popen([sys.executable, "-B", __file__, *a], env={**os.environ, "SIM_SOC": soc}) for *a, soc in (("watch", "19040", "90"), ("drive", "19050", "90"))]
        bad = max(p.wait() != 0 for p in both)  # the next one also runs "go1-start watch", so not at the same time
        sys.exit(bad or subprocess.run([sys.executable, "-B", __file__, "empty", "19060"], env={**os.environ, "SIM_SOC": "16"}).returncode)
