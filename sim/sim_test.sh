#!/bin/bash
# Closed-loop simulation test of the real go1-core + go1-policy. One run per argument line, in parallel.
# Usage: sim/sim_test.sh "vx=0.5" "jump=0.15 dist=0.3" ...   Needs MuJoCo (pip install mujoco) and
# MuJoCo Menagerie's unitree_go1. Env: PY (python with mujoco), MENAGERIE (path to unitree_go1), OUT (log dir).
set -u
export GO1_SIM=1
PY=${PY:-python3}; M=${MENAGERIE:?set MENAGERIE to mujoco_menagerie/unitree_go1}/scene.xml; OUT=${OUT:-/tmp/go1-sim}
mkdir -p "$OUT"; root=$(cd "$(dirname "$0")/.." && pwd)
i=0; jobs_to_wait=()
for args in "$@"; do
  i=$((i + 1)); port=$((18000 + i * 10)); secs=$(echo "$args" | sed -n 's/.*secs=\([0-9.]*\).*/\1/p'); secs=${secs:-6}
  (
    SIM_PORT=$port SIM_LOG="$OUT/$i.csv" "$PY" -I "$root/sim/sim_mcu.py" "$M" $(echo "$secs + 14" | bc) > "$OUT/$i.sim" 2>&1 &
    board=$!
    sleep 1.5
    "$PY" -I "$root/sim/sim_session.py" "$port" $args secs="$secs" > "$OUT/$i.run" 2> "$OUT/$i.core" || {
      cat "$OUT/$i.core" >&2
      kill "$board" 2>/dev/null || true
      wait "$board"
      exit 1
    }
    wait "$board" || exit 1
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
peak_tilt = max(math.acos(max(-1., min(1., math.cos(r)*math.cos(p)))) for r, p in zip(f("roll"), f("pitch")))
fell = min(z[a:b + 1]) < 0.15 or peak_tilt > .8
commands = dict(arg.split("=", 1) for arg in sys.argv[3].split())
if "jump" in commands:
    # Whole run after the stand-up. Body path only; the take-off height is .30 m.
    a = next(i for i, v in enumerate(t) if v >= 5.5)
    b = next((i for i, v in enumerate(t) if v >= 8.5), len(t) - 1)
    dx, dy, h = x[b] - x[a], y[b] - y[a], z[a:b + 1]
    c, s = math.cos(yaw[a]), math.sin(yaw[a])
    fell = min(h) < .13 or peak_tilt > .8
    print(f"{sys.argv[3]:28s} rise {100*(max(h)-.30):.1f} cm  length {c*dx+s*dy:+.2f} m  side {-s*dx+c*dy:+.2f} m  lowest {min(h):.2f} m  end height {z[b]:.2f} m  tilt {peak_tilt:.2f} rad  {'FELL' if fell else 'ok'}")
    sys.exit(int(fell))
stationary = all(float(commands.get(k, 0)) == 0 for k in ("vx", "vy", "yaw"))
if stationary:
    excursion = max(math.hypot(x[i]-x[a], y[i]-y[a]) for i in range(a, b+1))
    print(f"hold excursion {excursion*1000:.1f} mm")
    if excursion > .02:
        sys.exit("static hold exceeded 20 mm simulation regression threshold")
print(f"{sys.argv[3]:28s} forward {fwd/dt:+.2f} m/s  side {side/dt:+.2f} m/s  yaw {dyaw/dt:+.2f} rad/s  height {min(z[a:b+1]):.2f}-{max(z[a:b+1]):.2f} m  {'FELL' if fell else 'ok'}")
sys.exit(int(fell))
PYEOF
  ) &
  jobs_to_wait+=("$!")
done
result=0
for job in "${jobs_to_wait[@]}"; do wait "$job" || result=1; done
exit "$result"
