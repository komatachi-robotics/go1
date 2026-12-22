"""One supervised loopback-only simulation session for sim_test.sh."""
import os
from pathlib import Path
import select
import subprocess
import sys
import time


def main():
    root = Path(__file__).resolve().parents[1]
    binaries = Path(os.environ.get("CARGO_TARGET_DIR", root / "target")) / "release"
    port = int(sys.argv[1])
    endpoint = f"127.0.0.1:{port+1}"
    env = dict(os.environ, GO1_SIM="1", GO1_MCU=f"127.0.0.1:{port}",
               GO1_CORE_LISTEN=endpoint, GO1_CORE=endpoint, GO1_CORE_RT="0",
               GO1_POLICY=os.environ.get("GO1_POLICY", str(root / "models/walk.bin")))
    with subprocess.Popen([binaries/"go1-core"], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          env=env) as core:
        try:
            if not select.select([core.stdout], [], [], 3)[0]:
                raise RuntimeError("no simulation challenge")
            challenge = core.stdout.readline(128)
            if not challenge.startswith(b"SIM-") or not challenge.endswith(b"\n"):
                raise RuntimeError("invalid simulation challenge")
            core.stdin.write(challenge)
            core.stdin.flush()
            time.sleep(.5)
            if core.poll() is not None:
                raise RuntimeError("core exited")
            result = subprocess.run([binaries/"go1-policy", "run", *sys.argv[2:]], env=env)
            return result.returncode
        finally:
            core.stdin.close()
            time.sleep(.1)
            core.terminate()


if __name__ == "__main__":
    sys.exit(main())
