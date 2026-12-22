"""Run one MuJoCo walk and check Rust battery output without a control subscription."""
import json
import os
from pathlib import Path
import socket
import subprocess
import time
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot" / "health"))
from state_bms import Usage


def main():
    root = Path(__file__).resolve().parents[1]
    usage = Usage()
    samples = []
    errors = []
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
        receiver.bind(("127.0.0.1", 0))
        receiver.settimeout(.5)
        env = dict(os.environ, GO1_SIM_BMS="127.0.0.1:%d" % receiver.getsockname()[1])
        with subprocess.Popen(["bash", "tools/sim_test.sh", "vx=0.25 secs=4"],
                              cwd=root, env=env) as run:
            while run.poll() is None:
                try:
                    data = receiver.recv(1024)
                except socket.timeout:
                    continue
                report = json.loads(data)
                if (report.get("simulation") is not True or report.get("soc") != 90
                        or report.get("status") != "above_threshold"
                        or report.get("current_ma") != -1200 or report.get("pack_mv") != 24576
                        or report.get("cell_mv") != [4096]*6):
                    errors.append(report)
                    continue
                now = time.monotonic()
                samples.append((now, report["tick"]))
                usage.sample(now, report["pack_mv"], report["current_ma"])
        if run.returncode or errors or len(samples) < 30:
            raise SystemExit(f"simulation exit {run.returncode}, {len(samples)} samples, errors {errors[:2]}")
    if any(b[1] <= a[1] or b[0]-a[0] > .75 for a,b in zip(samples,samples[1:])):
        raise SystemExit("stale or interrupted simulation battery stream")
    rate = (len(samples)-1)/(samples[-1][0]-samples[0][0])
    result = usage.report(samples[-1][0])
    duration = samples[-1][0] - samples[0][0]
    if (abs(result["net_wh"] - 29.4912 * duration / 3600) > 1e-9
            or abs(result["net_mah"] - 1200 * duration / 3600) > 1e-9):
        raise SystemExit("incorrect simulated usage")
    print(json.dumps(dict(simulation=True, fixed_load=True, usage=result)))
    print(f"Simulated battery only · {len(samples)} reports at {rate:.2f} Hz")


if __name__ == "__main__":
    main()
