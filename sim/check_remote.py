"""Driving with the handheld remote only, in simulation: stand up, walk, turn, lose the radio, go back, jump, get up, lie down.

  MENAGERIE=.../unitree_go1 python sim/check_remote.py
"""
import json
import math
import random
import socket
import struct
import threading
import time
import urllib.request

from stack import Stack

L1, L2, A, B, X, Y, UP = 1 << 1, 1 << 5, 1 << 8, 1 << 9, 1 << 10, 1 << 11, 1 << 12


class Remote:
    """Sends 50 times per second, with the small noise of real sticks."""
    def __init__(self, port):
        self.to, self.buttons, self.sticks, self.mode, self.on = ("127.0.0.1", port), 0, (0, 0, 0), "live", True
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        while self.on:
            if self.mode == "live":
                fwd, left, turn = (v + random.uniform(-.01, .01) for v in self.sticks)
                data = struct.pack("<2BHffff", 0x55, 0x51, self.buttons, -left, -turn, 0, 0) + struct.pack("<f", fwd) + bytes(16)
                self.sock.sendto(b"HAND" + data, self.to)
            elif self.mode == "off":
                self.sock.sendto(b"HAND" + bytes(40), self.to)
            time.sleep(.02)  # "frozen": the board repeats the last values

    def press(self, *buttons):
        for b in buttons:
            self.buttons |= b
            time.sleep(.1)
        self.buttons = 0
        time.sleep(.1)


def main():
    s = Stack(90, port=19020)
    r = Remote(int(s.env["SIM_PORT"]))

    def state():
        with urllib.request.urlopen(f"http://{s.env['GO1_LISTEN']}/state", timeout=2) as f:
            return json.load(f)

    def wait(test, secs, what):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            v = state()
            if test(v):
                return v
            time.sleep(.05)
        raise SystemExit(f"no {what}: {v}\n{s.text('policy')}{s.text('core')}")

    def phase(name, secs=6):
        return wait(lambda v: v["phase"] == name, secs, name)

    def place():
        p = state()["pose"]
        return p["x"], p["y"], p["yaw_deg"]
    try:
        wait(lambda v: v["remote"], 3, "remote")
        r.sticks = (1, 0, 0); time.sleep(1)
        assert state()["phase"] == "passive", "a stick must not make a lying robot move"
        r.sticks = (0, 0, 0); time.sleep(.2)
        r.press(L2, A); phase("standing"); time.sleep(.5)

        a = place(); r.sticks = (1, 0, 0); time.sleep(4); r.sticks = (0, 0, 0); phase("standing"); b = place()
        print(f"walk 4 s at half speed: {b[0] - a[0]:.2f} m")
        assert .6 < b[0] - a[0] < 1.4
        r.press(UP); r.press(UP)
        r.sticks = (0, 0, 1); time.sleep(2); r.sticks = (0, 0, 0); phase("standing"); c = place()
        print(f"turn left 2 s: {c[2] - b[2]:.0f} deg")
        assert 30 < c[2] - b[2] < 100

        for mode, limit in (("off", 1.), ("frozen", 4.)):
            r.sticks = (1, 0, 0); time.sleep(.6)
            assert state()["phase"] == "walking"
            r.mode, t = mode, time.monotonic()
            phase("standing", 6); print(f"radio {mode}: stands after {time.monotonic() - t:.1f} s")
            assert time.monotonic() - t < limit + 1.5
            a = place(); r.mode = "live"; time.sleep(1)
            assert math.dist(a[:2], place()[:2]) < .15, "it must wait until the sticks were in the middle"
            r.sticks = (0, 0, 0); time.sleep(.3)

        r.press(L2, Y); wait(lambda v: v["mission"]["state"] == "returning", 2, "way back"); time.sleep(2)
        r.sticks = (0, .5, 0); wait(lambda v: v["mission"]["state"] == "cancelled", 1, "end of the mission by a stick")
        r.sticks = (0, 0, 0); phase("standing"); time.sleep(.3)
        r.press(L2, Y); wait(lambda v: v["mission"]["state"] == "arrived", 25, "arrival"); d = place()
        print(f"way back: {math.hypot(d[0], d[1]) * 100:.0f} cm from the start")
        assert math.hypot(d[0], d[1]) < .4
        phase("standing"); time.sleep(.5)
        r.press(L1, A); phase("jumping", 2); phase("standing"); time.sleep(.5)
        s.push(0, 0, 2, 9, 0, 0); phase("stopped", 3); time.sleep(1.5)
        r.press(L2, X); phase("standing", 10); print("thrown over, got up"); time.sleep(.5)
        r.press(L2, A); phase("passive", 8); time.sleep(1)
        r.press(L2, A); phase("standing"); time.sleep(.3)
        r.press(L2, B); v = phase("stopped", 1)
        assert v["fault"] == "Stopped by the remote", v
        print("remote passed")
    finally:
        r.on = False
        s.close()


if __name__ == "__main__":
    main()
