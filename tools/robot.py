"""Run our own controller on the real robot, from this computer over SSH.

  python tools/robot.py look [seconds]     start everything WITHOUT motor permission: zero torque, shows the state
  python tools/robot.py gentle             first tests, robot on a stand: 0.5 rad/s, 5 N.m
  python tools/robot.py full               all skills, robot on the floor, lying folded

gentle and full ask for "go" on the keyboard. Then drive at http://127.0.0.1:8000 or with
`go1ctl --robot ...` here. Enter or Ctrl-C stops: go1-core takes the permission back and brakes the joints.
A lost SSH connection does the same. Each run is recorded in ~/go1/runs/robot (GO1_RECORDS). Build first: make arm. GO1_PI: address, default pi@192.168.1.182.
"""
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
ARM = Path(os.environ.get("CARGO_TARGET_DIR", ROOT / "target")) / "aarch64-unknown-linux-gnu/release"
PI = os.environ.get("GO1_PI", "pi@192.168.1.182")
SSH = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", "-o", "ServerAliveInterval=1", "-o", "ServerAliveCountMax=2",
       "-o", "ExitOnForwardFailure=yes", "-o", "LogLevel=ERROR", "-o", "StrictHostKeyChecking=accept-new"]
DIR = "/home/pi/go1/live"
FILES = [ARM / n for n in ("go1-core", "go1-policy", "go1d")] + [ROOT / "models" / n for n in ("walk.bin", "jump.bin", "rise.bin")]
# The controller has CPU 3 for itself and the policy CPU 2: the kernel keeps both free of other work.
CORE = f"cd {DIR} && exec sudo -n env GO1_CORE_CPU=3 GO1_CORE_ARM_S=600 ./go1-core --robot"
REST = f"""cd {DIR}; export GO1_POLICY=walk.bin GO1_JUMP_POLICY=jump.bin GO1_RISE_POLICY=rise.bin GO1_BACKEND=policy GO1_RECORD=/dev/shm/go1.rec
export GO1_POINTS_LISTEN=192.168.123.161:8015 GO1_POINTS_DELAY=100 GO1_FACE=192.168.123.13:8017
export GO1_CAMERAS=face=http://192.168.123.13:8780/face.jpg,chin=http://192.168.123.13:8780/chin.jpg,left=http://192.168.123.14:8780/left.jpg,right=http://192.168.123.14:8780/right.jpg,belly=http://192.168.123.15:8780/belly.jpg
sudo -n -E chrt -f 50 taskset -c 2 ./go1-policy serve --robot & sleep .5; ./go1d --robot & cat > /dev/null; sudo -n pkill -x go1-policy; pkill -x go1d"""


def state():
    try:
        with urllib.request.urlopen("http://127.0.0.1:8000/state", timeout=1) as r:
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
    subprocess.run([*SSH, PI, f"mkdir -p {DIR}"], check=True, stdin=subprocess.DEVNULL)
    subprocess.run(["rsync", "-t", "-e", " ".join(SSH), *map(str, FILES), f"{PI}:{DIR}/"], check=True)
    core = subprocess.Popen([*SSH, PI, CORE + (" --gentle" if mode == "gentle" else "")], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    rest = None
    try:
        code = core.stdout.readline()
        if not code.startswith(b"ROBOT-"):
            raise SystemExit("go1-core did not start")
        rest = subprocess.Popen([*SSH, "-L", "127.0.0.1:8000:127.0.0.1:8000", PI, REST], stdin=subprocess.PIPE)
        time.sleep(3)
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
        print("Permission given. Drive at http://127.0.0.1:8000. Enter stops.", flush=True)
        ended = threading.Thread(target=input, daemon=True)
        ended.start()
        while ended.is_alive() and core.poll() is None and rest.poll() is None:
            time.sleep(.2)
        print(json.dumps(state()), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        # Closing the input takes the permission back: the joints brake at once. End the program after the fall is over.
        core.stdin.close()
        time.sleep(2 if mode != "look" else 0)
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
