"""Simulated Go1 motor board for testing the real stack (go1-core + go1-policy) in MuJoCo.

Speaks the low-level UDP protocol: answers every 614-byte LowCmd with an 820-byte LowState, like the
board at 192.168.123.10:8007. Physics runs in real time at 500 Hz. The robot starts lying on its belly.
Model: MuJoCo Menagerie unitree_go1 (position actuators replaced by torque motors).

  python3 -I sim/sim_mcu.py <menagerie>/unitree_go1/scene.xml [seconds]
  then: GO1_MCU=127.0.0.1:8007 GO1_CORE_LISTEN=127.0.0.1:8010 GO1_CORE_RT=0 go1-core
        GO1_CORE=127.0.0.1:8010 go1-policy run ...
Env: SIM_DAMPING (joint damping, default 0.1 N.m.s/rad), SIM_LOG (csv path), SIM_PORT (8007), SIM_VIEW (UDP ports of view.py, eyes.py and face.py), SIM_WORLD, SIM_LOAD (world.py).
SIM_REAL: how the robot differs from the perfect model, "delay=15,strength=0.8,...", see REAL. Used by check_real.py.
"""
import collections, sys, os, socket, struct, time, math, queue, threading
import numpy as np
import mujoco

xml = sys.argv[1]
duration = float(sys.argv[2]) if len(sys.argv) > 2 else 120.0
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import world
m = world.load(xml)
d = mujoco.MjData(m)
TAU_MAX = np.array([23.7, 23.7, 35.55] * 4)
for i in range(m.nu):  # position servo -> pure torque motor: force = ctrl
    m.actuator_gainprm[i, :] = 0; m.actuator_gainprm[i, 0] = 1
    m.actuator_biasprm[i, :] = 0
    m.actuator_ctrlrange[i] = [-TAU_MAX[i], TAU_MAX[i]]
m.dof_damping[6:] = float(os.environ.get("SIM_DAMPING", "0.1"))

LYING = np.array([0.0, 1.15, -2.72] * 4)
d.qpos[:3] = [0, 0, 0.5 if os.environ.get("SIM_WORLD") == "stand" else 0.12]; d.qpos[3:7] = [1, 0, 0, 0]; d.qpos[7:] = LYING
if os.environ.get("SIM_WORLD") == "stand":  # as the real robot hung on 2026-12-22: hips inward, lower legs held folded by friction
    d.qpos[7:] = [.85, .52, -2.70, -.67, .14, -2.71, .86, .89, -2.70, -.67, .87, -2.71]
    m.dof_frictionloss[6:] = 1.2
for _ in range(3500):  # settle 7 s, motors off: a hip slips after 4 s, and go1-core refuses a robot that moves
    mujoco.mj_step(m, d)

def crc32_words(b):
    c = 0xFFFFFFFF
    for (w,) in struct.iter_unpack("<I", b):
        for i in range(32):
            x = (c >> 31) & 1; c = (c << 1) & 0xFFFFFFFF
            if x ^ ((w >> (31 - i)) & 1): c ^= 0x04C11DB7
    return c

# delay: age of the measurements, ms. strength: of the motors. loss, damping: friction in the joints, N.m and N.m.s/rad. floor:
# friction of the ground. tilt: error of the attitude sensor in roll and pitch, degrees. zero: error of each joint angle, rad.
# noise: 1 = as in training while the motors push. At rest as measured on the real robot: gyro 0.0065, joints 0.007 rad/s. shift: the centre of mass is further back, m.
REAL = dict(delay=0, strength=1, loss=None, damping=None, floor=None, tilt=0, zero=0, noise=0, shift=0)
for part in filter(None, os.environ.get("SIM_REAL", "").split(",")):
    k, v = part.split("=")
    if k not in REAL: raise SystemExit(f"SIM_REAL: no {k}")
    REAL[k] = float(v)
if REAL["loss"] is not None: m.dof_frictionloss[6:] = REAL["loss"]
if REAL["damping"] is not None: m.dof_damping[6:] = REAL["damping"]
if REAL["floor"] is not None: m.geom_friction[:, 0] = REAL["floor"]
m.body("trunk").ipos[0] -= REAL["shift"]
rng = np.random.default_rng(1)
ZERO = REAL["zero"] * rng.choice([-1, 1], 12)
half = math.radians(REAL["tilt"]) / 2
WRONG = np.array([math.cos(half) ** 2, math.sin(half) * math.cos(half), math.sin(half) * math.cos(half), 0]); WRONG /= np.linalg.norm(WRONG)
old = collections.deque()  # measurements on their way

cmd_q = np.zeros(12); cmd_dq = np.zeros(12); cmd_tau = np.zeros(12); cmd_kp = np.zeros(12); cmd_kd = np.zeros(12)
servo = np.zeros(12, bool)

def parse_cmd(b):
    if len(b) < 614 or b[0] != 0xFE or b[1] != 0xEF or b[2] != 0xFF: return False
    for i in range(12):
        o = 22 + i * 27
        servo[i] = b[o] == 0x0A
        cmd_q[i], cmd_dq[i] = struct.unpack_from("<ff", b, o + 1)
        tau, kp, kd = struct.unpack_from("<hHH", b, o + 9)
        cmd_tau[i], cmd_kp[i], cmd_kd[i] = tau / 256.0, kp / 32.0, kd / 16.0
    return True

tick = 0
hand = bytes(40)  # the handheld remote, test only
feet = {mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n) for n in ("FR", "FL", "RR", "RL")}
touched = set()  # part of the robot, part of the world, second
def at_foot(c):
    if c.geom1 in feet or c.geom2 in feet: return True
    return min(math.dist(c.pos, d.geom_xpos[f]) for f in feet) < .06
hits = 0  # steps in which the robot touched the world with something else than a foot or the shin next to it
light = None
if carried := os.environ.pop("SIM_LOAD", None):  # built now: later it would hold the 500 Hz loop up for too long
    light = world.load(xml)
def drop_load():  # the robot hands its load over: the trunk becomes that of a robot without it
    if light is None: return
    b = m.body("trunk").id; m.geom("load").rgba[3] = 0
    for k in ("body_mass", "body_inertia", "body_ipos", "body_iquat"): getattr(m, k)[b] = getattr(light, k)[b]
    mujoco.mj_setConst(m, mujoco.MjData(m))
def state():
    noise = REAL["noise"] * (1 if cmd_kp.any() else .014)
    b = bytearray(820); b[0] = 0xFE; b[1] = 0xEF; b[2] = 0xFF
    quat = np.empty(4); mujoco.mju_mulQuat(quat, d.qpos[3:7], WRONG)
    w, x, y, z = quat
    struct.pack_into("<4f", b, 22, w, x, y, z)
    struct.pack_into("<3f", b, 38, *(d.qvel[3:6] + max(noise, .065 * (noise > 0)) * rng.normal(0, .1, 3)))  # free joint angular velocity is in the body frame
    R = np.empty(9); mujoco.mju_quat2Mat(R, quat); g = R.reshape(3, 3).T @ (d.qacc[:3] + np.array([0, 0, 9.81]))
    struct.pack_into("<3f", b, 50, *g)
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)); pitch = math.asin(max(-1, min(1, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    struct.pack_into("<3f", b, 62, roll, pitch, yaw)
    q, dq = d.qpos[7:] + ZERO + noise * rng.normal(0, .01, 12), d.qvel[6:] + noise * rng.normal(0, .5, 12)
    for i in range(12):
        o = 75 + i * 32
        b[o] = 0x0A
        struct.pack_into("<ff", b, o + 1, q[i], dq[i])
        struct.pack_into("<h", b, o + 11, int(max(-32767, min(32767, round(d.ctrl[i] * 256)))))
        b[o + 23] = 35
    # Synthetic six-cell fixture for the controller's BMS output.
    struct.pack_into("<4BiH4b10B", b, 715, 1, 0, 1, int(os.environ.get("SIM_SOC", "90")), -1200, 10,
                     23, 24, 24, 23, *([128]*6+[0]*4))
    struct.pack_into("<I", b, 755, tick)
    b[759:799] = hand
    return bytes(b)

if sys.platform == "darwin":  # real-time class, see go1-proto/src/lockout.rs
    import ctypes
    libc, base = ctypes.CDLL(None), (ctypes.c_uint32 * 2)()
    libc.mach_timebase_info(base)
    us = lambda n: n * 1000 * base[1] // base[0]
    libc.thread_policy_set(libc.mach_thread_self(), 2, (ctypes.c_uint32 * 4)(us(2000), us(500), us(1000), 1), 4)
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("127.0.0.1", int(os.environ.get("SIM_PORT", "8007"))))
sock.settimeout(0.002)
log = open(os.environ["SIM_LOG"], "w", buffering=1) if os.environ.get("SIM_LOG") else None
watchers = [int(p) for p in os.environ.get("SIM_VIEW", "").split(",") if p]
lines = queue.SimpleQueue()
def write_log():  # own thread: a busy disk held the 500 Hz loop up for 76 ms
    while (line := lines.get()) is not None: log.write(line)
    log.close()
writer = threading.Thread(target=write_log, daemon=True)
if log:
    lines.put("t,x,y,z,roll,pitch,yaw,vx," + ",".join(f"q{i}" for i in range(12)) + ",hits\n"); writer.start()
print(f"sim motor board on udp {sock.getsockname()}, robot lying, {duration:.0f} s", flush=True)
logged = sent = 0  # counted: a loop that takes several steps at once would miss a comparison of two times
t0 = time.monotonic(); sim_t = 0.0; last_print = -1; fallen = False; n_cmd = 0; last_cmd = -1.0
while sim_t < duration:
    try:
        b, peer = sock.recvfrom(2048)
        if b[:4] == b"PUSH" and len(b) == 28:  # test only: body speed change, m/s and rad/s
            d.qvel[:6] += struct.unpack("<6f", b[4:]); reply = False
        elif b == b"DROP":
            drop_load(); reply = False
        elif b[:4] == b"HAND" and len(b) == 44:
            hand = b[4:]; reply = False
        elif parse_cmd(b):
            n_cmd += 1; last_cmd = sim_t
            reply = True
        else:
            reply = False
    except socket.timeout:
        reply = False; peer = None
    # catch physics up with the wall clock
    while sim_t < time.monotonic() - t0:
        q, dq = d.qpos[7:] + ZERO, d.qvel[6:]
        tau = np.where(servo, cmd_kp * (cmd_q - q) + cmd_kd * (cmd_dq - dq) + cmd_tau, 0.0) * REAL["strength"]
        if sim_t - last_cmd > 0.05: tau[:] = 0.0  # the board stops driving when commands stop
        d.ctrl[:] = np.clip(tau, -TAU_MAX, TAU_MAX)
        mujoco.mj_step(m, d)
        bad = [c for c in d.contact if (m.geom_bodyid[c.geom1] == 0) != (m.geom_bodyid[c.geom2] == 0) and not at_foot(c)]
        hits += bool(bad)
        for c in bad:
            a, b = sorted((c.geom1, c.geom2), key=lambda g: m.geom_bodyid[g])
            key = m.body(m.geom_bodyid[b]).name, "block" if m.geom_type[a] == mujoco.mjtGeom.mjGEOM_BOX else "ground", int(sim_t)
            if key not in touched and n_cmd:
                touched.add(key); print("touch", *key, *(round(float(v), 2) for v in c.pos), file=sys.stderr, flush=True)
        sim_t += m.opt.timestep; tick += 2
    if reply:
        old.append((sim_t, state()))
        while len(old) > 1 and old[1][0] <= sim_t - REAL["delay"] / 1000: old.popleft()
        sock.sendto(old[0][1], peer)
    w, x, y, z = d.qpos[3:7]
    tilt = math.acos(max(-1, min(1, 1 - 2 * (x * x + y * y))))
    if log and int(sim_t * 50) != logged:
        logged = int(sim_t * 50)
        lines.put("%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f" % (sim_t, *d.qpos[:3], *[math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)), math.asin(max(-1,min(1,2*(w*y-z*x)))), math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))], d.qvel[0]) + "," + ",".join("%.4f" % v for v in d.qpos[7:]) + f",{hits}\n")
    if watchers and int(sim_t * 25) != sent:
        sent = int(sim_t * 25)
        for w in watchers: sock.sendto(d.qpos.tobytes(), ("127.0.0.1", w))
    if tilt > 1.2 and not fallen:
        fallen = True; print(f"t={sim_t:.2f} FELL: tilt {tilt:.2f} rad", flush=True)
    if int(sim_t) != last_print:
        last_print = int(sim_t)
        print(f"t={sim_t:5.1f} x={d.qpos[0]:+.2f} y={d.qpos[1]:+.2f} z={d.qpos[2]:.3f} tilt={tilt:.2f} vx={d.qvel[0]:+.2f} cmds={n_cmd}", flush=True)
print("FELL" if fallen else "did not fall", f"final x={d.qpos[0]:+.2f} y={d.qpos[1]:+.2f} z={d.qpos[2]:.3f}", flush=True)
if log:
    lines.put(None); writer.join()
