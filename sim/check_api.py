"""Whole chain in simulation: go1ctl -> go1d -> go1-policy serve -> go1-core -> simulated robot.

  MENAGERIE=.../unitree_go1 python sim/check_api.py

Stand up, walk, jump twice, fall and get up twice, lie down. Checks the motion of the simulated body, not only the replies.
"""
import csv
import json
from pathlib import Path
import socket
import subprocess
import time
import urllib.request

from stack import BIN, Stack


def main():
    s = Stack(60)
    env = s.env
    face = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)  # in place of go1-face
    face.bind(("127.0.0.1", int(env["GO1_FACE"].split(":")[1])))
    face.setblocking(False)

    def shown():
        out = []
        try:
            while True:
                out.append(face.recv(500).decode())
        except BlockingIOError:
            return out

    def ctl(*args, ok=True):
        r = subprocess.run([BIN / "go1ctl", *map(str, args)], env=env, capture_output=True, text=True, timeout=10)
        if ok and r.returncode:
            raise SystemExit(f"go1ctl {args}: {r.stdout} {r.stderr}")
        return r

    def wait(phase, secs):
        end, state = time.monotonic() + secs, {}
        while time.monotonic() < end:
            state = json.loads(ctl("state").stdout)
            if state.get("phase") == phase:
                return
            if state.get("phase") == "stopped" and phase != "getting_up":
                break
            time.sleep(.05)
        raise SystemExit(f"wanted phase {phase}: {state}\n" + s.text("policy"))

    def body():
        with open(s.log) as f:
            rows = list(csv.DictReader(f))[:-1]
        return [(float(r["x"]), float(r["y"]), float(r["z"])) for r in rows]
    try:
        assert ctl("jump", .1, ok=False).returncode, "a lying robot must refuse to jump"
        page = urllib.request.urlopen(urllib.request.Request(f"http://{env['GO1_LISTEN']}/", headers={"Accept": "text/html"}), timeout=2).read()
        assert b"<title>Go1</title>" in page, "no control page"
        ctl("stand"); wait("standing", 6)
        ctl("move", .5, 0, 0, 2); wait("walking", 1); wait("standing", 5)
        for height, length in ((.15, 0), (.10, .3)):
            assert ctl("jump", .5, ok=False).returncode, "a height over the limit must be refused"
            time.sleep(.3)
            k, (x, y, _) = len(body()), body()[-1]
            ctl("jump", height, length); wait("jumping", 1); wait("standing", 5)
            time.sleep(.3)
            rows = body()
            rise, far = max(r[2] for r in rows[k:]) - .30, ((rows[-1][0] - x) ** 2 + (rows[-1][1] - y) ** 2) ** .5
            print(f"jump {height*100:.0f} cm, {length:.1f} m: rise {rise*100:.1f} cm, length {far:.2f} m")
            assert abs(rise - height) < .04 and abs(far - length) < .1, "jump is wrong"
        if Path(env["GO1_RISE_POLICY"]).exists():
            for roll in (9, -9):
                s.push(0, 0, 2, roll, 0, 0)
                wait("stopped", 3)
                time.sleep(1.5)
                state = json.loads(ctl("state").stdout)
                assert state["can_get_up"], state
                start = time.monotonic()
                ctl("get-up"); wait("getting_up", 2); wait("standing", 8)
                time.sleep(.5)
                assert body()[-1][2] > .24, "not standing"
                print(f"fall and get up: {time.monotonic() - start - .5:.1f} s")
        for again in (True, False):
            ctl("lie-down"); wait("passive", 6)
            time.sleep(1)  # lying is not a fault: it can stand up again
            wait("passive", .1)
            if again:
                ctl("stand"); wait("standing", 6)
        print("lie down, stand up again, lie down")
        phases = [line.split()[1] for line in shown() if line.startswith("state ")]
        assert {"passive", "standing_up", "standing", "walking", "stopped"} <= set(phases), set(phases)
        assert ctl("light", "red", ok=False).returncode, "a wrong colour must be refused"
        assert ctl("sound", "song", ok=False).returncode, "an unknown sound must be refused"
        ctl("light", "#FF8000"); ctl("light", "auto"); ctl("sound", "horn")
        time.sleep(.2)
        assert [line for line in shown() if not line.startswith("state ")] == ["light ff8000", "light auto", "sound horn"]
        print("lights and sound: every state, colour and tone arrives")
        assert s.board.poll() is None
        print("API chain passed")
    finally:
        s.close()


if __name__ == "__main__":
    main()
