"""The whole control chain against a simulated robot: go1d -> go1-policy -> go1-core -> sim_mcu.py.

  make drive      then open http://127.0.0.1:8000 and drive

Needs MENAGERIE=.../unitree_go1. `check_api.py` uses the same chain for its test.
"""
import json
import os
from pathlib import Path
import select
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
BIN = Path(os.environ.get("CARGO_TARGET_DIR", ROOT / "target")) / "release"


class Stack:
    def __init__(self, secs, port=18900, http=None, view=False, world="", load=0, eyes=False, gentle=False, only_board=False, poses=False, face=False):
        self.tmp = Path(tempfile.mkdtemp())
        self.log = self.tmp / "body.csv"
        mcu, core, policy = (f"127.0.0.1:{port + i}" for i in range(3))
        http = f"127.0.0.1:{http or port + 3}"
        self.env = env = dict(
            os.environ, GO1_SIM="1", GO1_CORE_RT="0", GO1_MCU=mcu, GO1_CORE_LISTEN=core, GO1_CORE=core,
            GO1_POLICY=os.environ.get("GO1_POLICY") or str(ROOT / "models/walk.bin"), GO1_JUMP_POLICY=str(ROOT / "models/jump.bin"), GO1_RISE_POLICY=str(ROOT / "models/rise.bin"), GO1_BALANCE_POLICY=str(ROOT / "models/balance.bin"),
            GO1_POLICY_LISTEN=policy,
            GO1_POLICY_ADDR=policy, GO1_BACKEND="policy", GO1_LISTEN=http, GO1_API=http, SIM_PORT=str(port), SIM_LOG=str(self.log))
        if world:
            env["SIM_WORLD"] = world
        if load:
            env["SIM_LOAD"] = str(load)
        watchers = [port + 4] * view + [port + 5] * eyes + [port + 8] * poses + [port + 9] * face
        if watchers:
            env["SIM_VIEW"] = ",".join(map(str, watchers))
        env["GO1_FACE"] = f"127.0.0.1:{port + 7}"
        if eyes:
            env["GO1_POINTS_LISTEN"] = f"127.0.0.1:{port + 6}"
        if face:
            env.update(GO1_CAMERAS=f"face=http://127.0.0.1:{port + 9}/face.jpg", GO1_MARKER_LENS=str(self.tmp / "face.map"), GO1_PICTURE_DELAY="200")
        self.procs, self.logs = [], []
        try:
            if view:
                env.update(GO1_SIM_IMAGE=str(self.tmp / "view.jpg"), GO1_MAX_VX="1.5", GO1_MAX_VY="0.5", GO1_MAX_YAW="1.0", GO1_CORE_ARM_S="86400")
                v = self.start("view", [sys.executable, "-I", ROOT / "sim/view.py", self.scene(), str(port + 4), env["GO1_SIM_IMAGE"]], stdout=subprocess.PIPE)
                select.select([v.stdout], [], [], 20)  # opening the graphics card would disturb the 500 Hz board
            if eyes:
                e = self.start("eyes", [sys.executable, "-I", ROOT / "sim/eyes.py", self.scene(), str(port + 5), str(port + 6)], stdout=subprocess.PIPE)
                select.select([e.stdout], [], [], 20)
            if face:
                f = self.start("face", [sys.executable, "-I", ROOT / "sim/face.py", self.scene(), str(port + 9), env["GO1_MARKER_LENS"]], stdout=subprocess.PIPE)
                select.select([f.stdout], [], [], 20)
            self.board = self.start("board", [sys.executable, "-I", ROOT / "sim/sim_mcu.py", self.scene(), str(secs)])
            time.sleep(1.5)
            if only_board:  # go1-start brings the other programs
                env["GO1_CORE_ARM_S"] = "31536000"
                return
            p = self.start("core", [BIN / "go1-core", *["--gentle"] * gentle], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
            if not select.select([p.stdout], [], [], 3)[0]:
                raise SystemExit("go1-core did not start:\n" + self.text("core"))
            p.stdin.write(p.stdout.readline(128)); p.stdin.flush()
            time.sleep(.5)
            self.start("policy", [BIN / "go1-policy", "serve"])
            self.start("api", [BIN / "go1d"])
            time.sleep(.7)
        except BaseException:
            self.close()
            raise

    @staticmethod
    def scene():
        return Path(os.environ["MENAGERIE"]) / "scene.xml"

    def start(self, name, args, **kw):
        log = open(self.tmp / f"{name}.log", "w")
        self.logs.append(log)
        self.procs.append(subprocess.Popen(args, env=self.env, stderr=log, **{"stdout": subprocess.DEVNULL, **kw}))
        return self.procs[-1]

    def push(self, *speed):
        """Change the speed of the simulated body: x, y, z in m/s, then roll, pitch, yaw in rad/s."""
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.sendto(b"PUSH" + struct.pack("<6f", *speed), ("127.0.0.1", int(self.env["SIM_PORT"])))

    def drop_load(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.sendto(b"DROP", ("127.0.0.1", int(self.env["SIM_PORT"])))

    def text(self, name):
        return (self.tmp / f"{name}.log").read_text()

    def stopped(self):
        """Why the simulation cannot continue, or None."""
        if any(p.poll() is not None for p in self.procs):
            return "A program ended"
        try:
            with urllib.request.urlopen(f"http://{self.env['GO1_LISTEN']}/state", timeout=2) as r:
                state = json.load(r)
        except OSError:
            return "go1d does not answer"
        if state.get("can_get_up") and Path(self.env["GO1_RISE_POLICY"]).exists():
            return None
        return (state["fault"] or "The control program stopped") if state.get("phase") == "stopped" else None

    def close(self):
        for p in reversed(self.procs):
            p.terminate()
        for p in self.procs:
            p.wait(timeout=5)
        for log in self.logs:
            log.close()


if __name__ == "__main__":
    port = int(os.environ.get("PORT", 8000))
    # A normal kill must also stop the programs started here.
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    try:
        while True:
            s = Stack(86400, http=port, view=True)
            print(f"Simulated robot ready: http://127.0.0.1:{port}  (Ctrl-C stops it)", flush=True)
            try:
                while (why := s.stopped()) is None:
                    time.sleep(.5)
                print(f"{why}. New robot in 3 s. Logs: {s.tmp}", flush=True)
                time.sleep(3)  # leave the reason on the page
            finally:
                s.close()
    except KeyboardInterrupt:
        pass
