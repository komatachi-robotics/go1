#!/bin/bash
# Closed-loop simulation test of the real go1-core + go1-policy. One run per argument line, in parallel.
# Usage: tools/sim_test.sh "vx=0.5" "gait=pronk vx=0.3" ...   Needs MuJoCo (pip install mujoco) and
# MuJoCo Menagerie's unitree_go1. Env: PY (python with mujoco), MENAGERIE (path to unitree_go1), OUT (log dir).
set -u
export GO1_SIM=1
PY=${PY:-python3}; M=${MENAGERIE:?set MENAGERIE to mujoco_menagerie/unitree_go1}/scene.xml; OUT=${OUT:-/tmp/go1-sim}
mkdir -p "$OUT"; root=$(cd "$(dirname "$0")/.." && pwd)
i=0
for args in "$@"; do
  i=$((i + 1)); port=$((18000 + i * 10)); secs=$(echo "$args" | sed -n 's/.*secs=\([0-9.]*\).*/\1/p'); secs=${secs:-6}
  (
    SIM_PORT=$port SIM_LOG="$OUT/$i.csv" "$PY" -I "$root/tools/sim_mcu.py" "$M" $(echo "$secs + 14" | bc) > "$OUT/$i.sim" 2>&1 &
    sleep 1.5
    GO1_MCU=127.0.0.1:$port GO1_CORE_LISTEN=127.0.0.1:$((port + 1)) GO1_CORE_RT=0 "${CARGO_TARGET_DIR:-$root/target}/release/go1-core" > "$OUT/$i.core" 2>&1 &
    core=$!; sleep 0.5
    GO1_POLICY="$root/models/wtw.bin" GO1_CORE=127.0.0.1:$((port + 1)) "${CARGO_TARGET_DIR:-$root/target}/release/go1-policy" run $args secs=$secs > "$OUT/$i.run" 2>&1
    kill $core; wait
    "$PY" -I - "$OUT/$i.csv" "$secs" "$args" <<'PYEOF'
import sys, csv, math
rows = [r for r in csv.DictReader(open(sys.argv[1]))]; secs = float(sys.argv[2])
f = lambda k: [float(r[k]) for r in rows]
t, x, y, z, yaw = f("t"), f("x"), f("y"), f("z"), f("yaw")
# walking window: policy starts ~1.5 s (sim start) + 0.5 + 4 s stand-up/hold; skip the first second of walking
a = next(i for i, v in enumerate(t) if v >= 7.0); b = next((i for i, v in enumerate(t) if v >= 6.0 + secs), len(t) - 1)
dt = t[b] - t[a]
dx, dy = x[b] - x[a], y[b] - y[a]
dyaw = math.atan2(math.sin(yaw[b] - yaw[a]), math.cos(yaw[b] - yaw[a]))
c, s = math.cos(yaw[a]), math.sin(yaw[a])
fwd, side = c * dx + s * dy, -s * dx + c * dy
fell = min(z[a:b + 1]) < 0.15
print(f"{sys.argv[3]:28s} forward {fwd/dt:+.2f} m/s  side {side/dt:+.2f} m/s  yaw {dyaw/dt:+.2f} rad/s  height {min(z[a:b+1]):.2f}-{max(z[a:b+1]):.2f} m  {'FELL' if fell else 'ok'}")
PYEOF
    tail -1 "$OUT/$i.run" | grep -E "stopped|fault [1-9]" || true
  ) &
done
wait
