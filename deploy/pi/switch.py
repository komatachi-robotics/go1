"""On the robot's Pi: change to another version of our controller. Called by start.sh. Python 3.7, no other packages.

  switch.py to VERSION [watch|drive]    also installs the start at power-on, when a mode is given
  switch.py back                        to the version before
  switch.py state

~/go1/service/versions/NAME holds each version with SHA256SUMS; `current` and `previous` point to two of them.
A new version first runs WITHOUT motor permission. Only when it is healthy does `current` change, in one step: after a
power cut the robot starts either the old or the new version, never a mixture. If it then fails, the old one comes back.
"""
import fcntl
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
import urllib.request

UNIT = "/etc/systemd/system/go1@.service"
KEEP = 4


class Refused(Exception):
    pass


class Robot:
    """The real robot: systemd runs go1@watch or go1@drive."""
    url = "http://127.0.0.1:8000/state"

    @staticmethod
    def systemctl(*args):
        return subprocess.run(["sudo", "-n", "systemctl", *args], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0

    def active(self):
        return next((m for m in ("drive", "watch") if self.systemctl("is-active", "-q", "go1@" + m)), None)

    def start(self, mode, base):
        self.systemctl("start", "go1@" + mode)

    def stop(self, mode):
        self.systemctl("stop", "go1@" + mode)

    def trial(self, folder):
        lines = [l for l in (folder / "go1.env").read_text().splitlines() if l and not l.startswith("#")]
        return subprocess.Popen(["sudo", "-n", "env", *lines, "./go1-start", "watch", "--robot"], cwd=str(folder), stdin=subprocess.DEVNULL)

    def end(self, trial):
        """The trial belongs to root, so root must end it. sudo hands the signal on to go1-start, which stops its programs."""
        for sig, secs in (("TERM", 15), ("KILL", 5)):
            if trial.poll() is None:
                subprocess.run(["sudo", "-n", "kill", "-" + sig, str(trial.pid)])
            try:
                return trial.wait(timeout=secs)
            except subprocess.TimeoutExpired:
                pass

    def install(self, folder, mode):
        """Start at power-on. Drive starts at the next power-on only."""
        done = subprocess.run(["sudo", "-n", "cp", str(folder / "go1@.service"), UNIT]).returncode == 0 and self.systemctl("daemon-reload")
        for m in ("watch", "drive"):
            done = done and (self.systemctl("enable", "go1@" + m) if m == mode else self.systemctl("disable", "go1@" + m) or True)
        if not done:
            raise Refused("could not install the service")

    def state(self):
        try:
            with urllib.request.urlopen(self.url, timeout=2) as r:
                return json.loads(r.read().decode())
        except (OSError, ValueError):
            return {}


def link(base, name, target):
    new = base / (name + ".new")
    if new.is_symlink():
        new.unlink()
    new.symlink_to(target)
    os.replace(str(new), str(base / name))


def points_to(base, name):
    p = base / name
    return Path(os.readlink(str(p))).name if p.is_symlink() else None


def whole(folder):
    """Every listed file is there and unchanged."""
    try:
        lines = (folder / "SHA256SUMS").read_text().splitlines()
        return bool(lines) and all(hashlib.sha256((folder / l.split()[1]).read_bytes()).hexdigest() == l.split()[0] for l in lines)
    except (OSError, IndexError):
        return False


def healthy(robot, alive=lambda: True, secs=20):
    """The motor board answers and the robot lies ready, for 3 s without a break. Returns None or what is wrong."""
    end, good, s = time.monotonic() + secs, None, {}
    while time.monotonic() < end:
        if not alive():
            return "it ended"
        s, now = robot.state(), time.monotonic()
        good = (good or now) if s.get("connected") and s.get("phase") == "passive" else None
        if good and now - good >= 3:
            return None
        time.sleep(.25)
    return s.get("fault") or ("phase " + str(s.get("phase")) if s else "no answer")


def switch(base, name, robot, mode=None, say=print):
    folder, old = base / "versions" / name, points_to(base, "current")
    if not whole(folder):
        raise Refused("%s is incomplete or damaged" % name)
    ran = robot.active()
    phase = robot.state().get("phase")
    if phase not in (None, "passive"):
        raise Refused("the robot must lie down first (now: %s)" % phase)
    if ran:
        robot.stop(ran)
    try:
        trial = robot.trial(folder)
        try:
            wrong = healthy(robot, lambda: trial.poll() is None)
        finally:
            robot.end(trial)
        if wrong:
            raise Refused("%s failed the test without motors: %s. Nothing changed" % (name, wrong))
        if mode:
            robot.install(folder, mode)
        if old and old != name:
            link(base, "previous", "versions/" + old)
        link(base, "current", "versions/" + name)
        os.sync()
    except BaseException:
        if ran:
            robot.start(ran, base)
        raise
    run = "watch" if mode == "watch" else ran if not mode else None
    if run:
        robot.start(run, base)
        wrong = healthy(robot)
        if wrong and old and old != name:
            robot.stop(run)
            link(base, "current", "versions/" + old)
            os.sync()
            robot.start(run, base)
            raise Refused("%s failed after the change: %s. %s is back: %s" % (name, wrong, old, healthy(robot) or "healthy"))
        if wrong:
            raise Refused("%s runs but is not healthy: %s" % (name, wrong))
    say("current: %s, %s" % (name, run + " runs, healthy" if run else "tested without motors, not running now"))
    if mode == "drive":
        say("drive: from the next power-on")
    used = {name, points_to(base, "previous")}
    others = sorted((p for p in (base / "versions").iterdir() if p.name not in used), key=lambda p: p.stat().st_mtime, reverse=True)
    for p in others[KEEP - 2:]:
        shutil.rmtree(str(p))


def main(args, base, robot):
    if args == ["state"]:
        print("current: %s, previous: %s, runs: %s" % (points_to(base, "current"), points_to(base, "previous"), robot.active()))
        return
    if args == ["back"]:
        args = ["to", points_to(base, "previous") or ""]
        if not args[1]:
            raise Refused("there is no version before")
    if len(args) not in (2, 3) or args[0] != "to" or args[2:] not in ([], ["watch"], ["drive"]) or "/" in args[1]:
        raise SystemExit(__doc__)
    # A lost connection must not stop this halfway.
    for s in (signal.SIGHUP, signal.SIGPIPE):
        signal.signal(s, signal.SIG_IGN)
    with open(str(base / "lock"), "w") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            raise Refused("another change runs")
        switch(base, args[1], robot, *args[2:])


if __name__ == "__main__":
    try:
        main(sys.argv[1:], Path(os.environ.get("GO1_SERVICE_DIR", "/home/pi/go1/service")), Robot())
    except Refused as e:
        raise SystemExit("not changed: " + str(e) if "is back" not in str(e) else str(e))
