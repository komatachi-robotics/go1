"""A mission under jamming, in simulation.

  MENAGERIE=.../unitree_go1 python sim/check_link.py

Path 1 is dead. Path 2 loses 90 % of all packets, both ways. An order must still arrive and be confirmed.
Then both paths die. The robot must finish its way, wait, and come back by itself because it hears nothing.
"""
import json
import random
import socket
import subprocess
import threading
import time
import urllib.request

from stack import BIN, Stack

ROBOT, AIR, DEAD = 18970, 18971, 18972


class Air:
    """Radio channel between operator (port AIR) and robot (port ROBOT)."""
    loss = .9

    def __init__(self):
        self.near, self.far = (socket.socket(socket.AF_INET, socket.SOCK_DGRAM) for _ in range(2))
        self.near.bind(("127.0.0.1", AIR))
        self.operator, self.carried, self.lost, self.rng = None, 0, 0, random.Random(4)
        for sock in (self.near, self.far):
            threading.Thread(target=self.run, args=(sock,), daemon=True).start()
        self.far.sendto(b"", ("127.0.0.1", ROBOT))

    def run(self, sock):
        while True:
            b, who = sock.recvfrom(256)
            if sock is self.near:
                self.operator = who
            if self.rng.random() < self.loss:
                self.lost += 1
                continue
            self.carried += 1
            if sock is self.near:
                self.far.sendto(b, ("127.0.0.1", ROBOT))
            elif self.operator:
                self.near.sendto(b, self.operator)


def main():
    s = Stack(120, port=18960)
    try:
        key = s.tmp / "key"
        subprocess.run([BIN / "go1-link", "key", key], check=True)
        robot = s.start("link", [BIN / "go1-link", "robot", key, f"udp:127.0.0.1:{ROBOT}"])
        time.sleep(.3)
        air = Air()

        def order(*words, secs=40):
            r = subprocess.run([BIN / "go1-link", "operator", key, f"udp:127.0.0.1:{DEAD}", f"udp:127.0.0.1:{AIR}", "--", *map(str, words)],
                               env=dict(s.env, GO1_LINK_SECS=str(secs)), capture_output=True, text=True, timeout=secs + 5)
            print(" ".join(map(str, words)) + ":", (r.stdout + r.stderr).strip().replace("\n", " | "), flush=True)
            return r.returncode

        def state():
            with urllib.request.urlopen(f"http://{s.env['GO1_LISTEN']}/state", timeout=2) as r:
                return json.load(r)

        def wait(test, secs, what):
            end = time.monotonic() + secs
            while time.monotonic() < end:
                v = state()
                if test(v):
                    return v
                time.sleep(.2)
            raise SystemExit(f"no {what}: {v}\n{s.text('policy')}{s.text('link')}")

        assert order("stand") == 0
        wait(lambda v: v["phase"] == "standing", 8, "stand")
        assert order("goto", 2, 1, .5, 8) == 0, "the order did not get through"
        air.loss = 1.
        print(f"90 % loss: {air.carried} packets arrived, {air.lost} lost. Now everything is jammed.", flush=True)
        assert order("stop", secs=1) != 0, "nothing may be confirmed now"
        v = wait(lambda v: v["mission"]["state"] in ("arrived", "returning"), 30, "arrival")
        print("arrived alone:", v["pose"]["x"], v["pose"]["y"], flush=True)
        wait(lambda v: v["mission"]["state"] == "returning", 15, "return after silence")
        v = wait(lambda v: v["mission"]["state"] == "arrived", 30, "way back")
        print("came back alone:", v["pose"]["x"], v["pose"]["y"], flush=True)
        assert abs(v["pose"]["x"]) < .4 and abs(v["pose"]["y"]) < .4
        assert robot.poll() is None
        print("jamming check passed")
    finally:
        s.close()


if __name__ == "__main__":
    main()
