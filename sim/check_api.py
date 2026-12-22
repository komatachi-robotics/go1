"""Whole chain in simulation: go1ctl -> go1d -> go1-policy serve -> go1-core -> simulated robot.

  MENAGERIE=.../unitree_go1 python sim/check_api.py

Stand up, walk, jump twice, lie down. Checks the motion of the simulated body, not only the replies.
"""
import csv
import json
import os
from pathlib import Path
import select
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
BIN = Path(os.environ.get("CARGO_TARGET_DIR", ROOT / "target")) / "release"
MCU, CORE, POLICY, HTTP = (f"127.0.0.1:{p}" for p in (18900, 18901, 18902, 18903))


def main():
    tmp = Path(tempfile.mkdtemp())
    path = tmp / "body.csv"
    env = dict(os.environ, GO1_SIM="1", GO1_CORE_RT="0", GO1_MCU=MCU, GO1_CORE_LISTEN=CORE, GO1_CORE=CORE,
               GO1_POLICY=str(ROOT / "models/walk.bin"), GO1_JUMP_POLICY=str(ROOT / "models/jump.bin"),
               GO1_POLICY_LISTEN=POLICY, GO1_POLICY_ADDR=POLICY, GO1_BACKEND="policy", GO1_LISTEN=HTTP, GO1_API=HTTP,
               SIM_PORT="18900", SIM_LOG=str(path))
    procs, logs = [], []

    def start(name, args, **kw):
        log = open(tmp / f"{name}.log", "w")
        logs.append(log)
        procs.append(subprocess.Popen(args, env=env, stderr=log, **kw))
        return procs[-1]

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
            if state.get("phase") == "stopped":
                break
            time.sleep(.05)
        raise SystemExit(f"wanted phase {phase}: {state}\n" + (tmp / "policy.log").read_text())

    def body():
        with open(path) as f:
            rows = list(csv.DictReader(f))[:-1]
        return [(float(r["x"]), float(r["y"]), float(r["z"])) for r in rows]
    try:
        board = start("board", [sys.executable, "-I", ROOT / "sim/sim_mcu.py", Path(os.environ["MENAGERIE"]) / "scene.xml", "60"],
                      stdout=subprocess.DEVNULL)
        time.sleep(1.5)
        core = start("core", [BIN / "go1-core"], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        if not select.select([core.stdout], [], [], 3)[0]:
            raise SystemExit("go1-core did not start")
        core.stdin.write(core.stdout.readline(128)); core.stdin.flush()
        time.sleep(.5)
        start("policy", [BIN / "go1-policy", "serve"], stdout=subprocess.DEVNULL)
        start("api", [BIN / "go1d"], stdout=subprocess.DEVNULL)
        time.sleep(.7)
        assert ctl("jump", .1, ok=False).returncode, "a lying robot must refuse to jump"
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
        ctl("lie-down"); wait("passive", 6)
        assert board.poll() is None
        print("API chain passed")
    finally:
        for p in reversed(procs):
            p.terminate()
        for p in procs:
            p.wait(timeout=5)
        for log in logs:
            log.close()


if __name__ == "__main__":
    main()
