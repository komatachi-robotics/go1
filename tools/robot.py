"""Run our own controller on the real robot, from this computer over SSH.

  python tools/robot.py look [seconds]     start everything WITHOUT motor permission: zero torque, shows the state
  python tools/robot.py gentle             first tests, robot on a stand: 0.5 rad/s, 5 N.m
  python tools/robot.py full               all skills, robot on the floor, lying folded

gentle and full ask for "go" on the keyboard. Then drive at the address that is shown (http://127.0.0.1:8000, or the next free
port: a simulated robot may use 8000) or with `GO1_API=<address> go1ctl --robot ...` here. Enter or Ctrl-C stops: go1-core takes the permission back and brakes the joints.
When the connection is silent for 1.5 s, the robot stops, lies down softly by itself and gets no more orders (GO1_LEASH). Each run is recorded in ~/go1/runs/robot (GO1_RECORDS). Build first: make arm. GO1_PI: address, default pi@192.168.1.182.
"""
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import threading
import time
import urllib.request

ROOT = Path(__file__).resolve().parents[1]


def free_port():
    for port in range(8000, 8050):
        with socket.socket() as s:
            if s.connect_ex(("127.0.0.1", port)):
                return port
    raise SystemExit("no free port from 8000 to 8049")


PORT = free_port()
ARM = Path(os.environ.get("CARGO_TARGET_DIR", ROOT / "target")) / "aarch64-unknown-linux-gnu/release"
PI = os.environ.get("GO1_PI", "pi@192.168.1.182")
SSH = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", "-o", "ServerAliveInterval=1", "-o", "ServerAliveCountMax=10",
       "-o", "ExitOnForwardFailure=yes", "-o", "LogLevel=ERROR", "-o", "StrictHostKeyChecking=accept-new"]
DIR = "/home/pi/go1/live"
FILES = [ARM / n for n in ("go1-core", "go1-policy", "go1d")] + [ROOT / "models" / n for n in ("walk.bin", "jump.bin", "rise.bin", "balance.bin")] + [ROOT / "deploy/pi/go1.env"]
# The controller has CPU 3 for itself and the policy CPU 2: the kernel keeps both free of other work.
CORE = f"cd {DIR} && exec sudo -n env $(grep -h ^GO1_CORE go1.env) GO1_CORE_ARM_S=600 ./go1-core --robot"
REST = f"""cd {DIR}; set -a; . ./go1.env; set +a; export GO1_RECORD=/dev/shm/go1.rec GO1_LEASH=1.5
sudo -n -E chrt -f 50 taskset -c 2 ./go1-policy serve --robot & sleep .5; ./go1d --robot & cat > /dev/null; sudo -n pkill -x go1-policy; pkill -x go1d"""


def state():
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{PORT}/state", timeout=1) as r:
            return json.load(r)
    except OSError as e:
        return {"error": str(e)}


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else ""
    if mode not in ("look", "gentle", "full"):
        raise SystemExit(__doc__)
    for f in FILES:
        if not f.exists():
            raise SystemExit(f"{f} is missing: make arm")
    if subprocess.run([*SSH, PI, f"mkdir -p {DIR}; ! systemctl is-active -q go1@watch go1@drive"], stdin=subprocess.DEVNULL).returncode:
        raise SystemExit("not reachable, or our controller runs there by itself: deploy/pi/start.sh state, then off")
    subprocess.run(["rsync", "-t", "-e", " ".join(SSH), *map(str, FILES), f"{PI}:{DIR}/"], check=True)
    core = subprocess.Popen([*SSH, PI, CORE + (" --gentle" if mode == "gentle" else "")], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    rest = None
    try:
        code = core.stdout.readline()
        if not code.startswith(b"ROBOT-"):
            raise SystemExit("go1-core did not start")
        rest = subprocess.Popen([*SSH, "-L", f"127.0.0.1:{PORT}:127.0.0.1:8000", PI, REST], stdin=subprocess.PIPE)
        time.sleep(3)
        if rest.poll() is not None or not state().get("connected"):
            raise SystemExit(f"no connection to the controller on the robot: {state()}")
        print(json.dumps(state()), flush=True)
        if mode == "look":
            end = time.monotonic() + float(sys.argv[2] if len(sys.argv) > 2 else 10)
            while time.monotonic() < end and core.poll() is None and rest.poll() is None:
                time.sleep(1)
            print(json.dumps(state()), flush=True)
            return
        if input(f"{mode}: the motors get power. Hands and cables clear, someone at the power button? Type go: ").strip() != "go":
            return
        core.stdin.write(code); core.stdin.flush()
        print(f"Permission given. Drive at http://127.0.0.1:{PORT}. Enter stops.", flush=True)
        ended = threading.Thread(target=input, daemon=True)
        ended.start()
        while ended.is_alive() and core.poll() is None and rest.poll() is None:
            state()  # the robot hears that this computer is still there
            time.sleep(.2)
        print(json.dumps(state()), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        # Closing the input takes the permission back: the joints brake at once. End the program after the fall is over.
        core.stdin.close()
        time.sleep({"look": 0, "gentle": 6, "full": 2}[mode])  # in the air braked legs sink for some seconds
        if rest:
            rest.stdin.close()
            rest.wait(timeout=10)
        subprocess.run([*SSH, PI, "sudo -n pkill -x go1-core"], stdin=subprocess.DEVNULL)
        core.wait(timeout=10)
        if rest:
            keep = Path(os.environ.get("GO1_RECORDS", Path.home() / "go1/runs/robot"))
            keep.mkdir(parents=True, exist_ok=True)
            subprocess.run(["rsync", "-e", " ".join(SSH), f"{PI}:/dev/shm/go1.rec", str(keep / time.strftime(f"%Y%m%d-%H%M%S-{mode}.rec"))])


if __name__ == "__main__":
    main()
