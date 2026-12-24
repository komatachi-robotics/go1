"""Updates of our controller, in simulation: good, damaged, broken, broken only with motors, robot standing, and back.

  MENAGERIE=.../unitree_go1 python sim/check_update.py
"""
import hashlib
import shutil
import subprocess
import sys
import time

from check_remote import A, L2, Remote
from stack import BIN, ROOT, Stack
sys.path.insert(0, str(ROOT / "deploy/pi"))
import switch


class Sim(switch.Robot):
    """Runs the versions as systemd does on the robot."""
    def __init__(self, env):
        self.env, self.url, self.run, self.mode, self.installed = env, f"http://{env['GO1_LISTEN']}/state", None, None, None

    def active(self): return self.mode
    def install(self, folder, mode): self.installed = mode

    def start(self, mode, base):
        self.mode, self.run = mode, self.launch(base / "current", mode)

    def stop(self, mode):
        self.run.terminate(); self.run.wait(timeout=10); self.mode = None

    def trial(self, folder): return self.launch(folder, "watch")

    def end(self, trial): trial.terminate(); trial.wait(timeout=15)

    def launch(self, folder, mode):
        return subprocess.Popen(["./go1-start", mode], cwd=folder, env=self.env, stdin=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def version(base, name, change=None):
    d = base / "versions" / name
    d.mkdir(parents=True)
    for n in ("go1-start", "go1-core", "go1-policy", "go1d"):
        shutil.copy(BIN / n, d)
    if change:
        change(d)
    (d / "SHA256SUMS").write_text("".join(f"{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.name}\n" for p in sorted(d.iterdir())))
    return d


def script(d, name, text):
    (d / name).write_text("#!/bin/sh\n" + text); (d / name).chmod(0o755)


def only_watch(d):
    (d / "go1-start").rename(d / "real-start")
    script(d, "go1-start", '[ "$1" = drive ] && exit 1\nexec ./real-start "$@"\n')


def main():
    s = Stack(110, port=19070, only_board=True)
    remote, robot, base, said = Remote(19070), Sim(s.env), s.tmp / "service", []

    def to(name, mode=None):
        try:
            switch.switch(base, name, robot, mode, said.append); result = said[-1]
        except switch.Refused as e:
            result = str(e)
        now = switch.points_to(base, "current")
        print(f"{name}: {result}", flush=True)
        return now, result
    try:
        version(base, "one")
        assert to("one", "watch")[0] == "one" and (robot.mode, robot.installed) == ("watch", "watch")
        robot.stop("watch"); robot.start("drive", base); assert switch.healthy(robot) is None  # as after the next power-on
        with open(version(base, "damaged") / "go1-core", "ab") as f:
            f.write(b"x")
        assert to("damaged")[0] == "one" and robot.mode == "drive"
        version(base, "crash", lambda d: script(d, "go1-policy", "exit 1\n"))
        now, why = to("crash"); assert now == "one" and "Nothing changed" in why and switch.healthy(robot) is None
        version(base, "two")
        assert to("two")[0] == "two" and robot.mode == "drive" and switch.points_to(base, "previous") == "one"
        version(base, "three", only_watch)
        now, why = to("three"); assert now == "two" and "two is back: healthy" in why, why
        remote.press(L2, A)
        for _ in range(60):
            if (phase := robot.state().get("phase")) == "standing": break
            time.sleep(.1)
        assert phase == "standing", phase
        now, why = to("one"); assert now == "two" and "lie down first" in why and robot.state()["phase"] in ("standing", "standing_up"), why
        kept = sorted(p.name for p in (base / "versions").iterdir())
        assert {"one", "two"} <= set(kept) and len(kept) <= 5, kept
        print("update passed")
    finally:
        remote.on = False
        if robot.mode:
            robot.stop(robot.mode)
        s.close()


if __name__ == "__main__":
    main()
