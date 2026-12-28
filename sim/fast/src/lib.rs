//! Many Go1 robots in MuJoCo, stepped in parallel, for training on a normal computer.
//!
//! One `step` is one policy tick (20 ms): 5 physics steps with the joint servo of the motor board
//! (torque = kp (target - q) - kd dq), a command delay and torque limits. Each robot has its own
//! friction, mass, motor strength, damping and delay, and gets pushes. Joint order is that of the
//! robot: FR, FL, RR, RL x (hip, thigh, calf).

mod ground;
use ground::{Ground, PERIOD};
use std::ffi::{c_char, c_int, c_void, CStr, CString};
use std::sync::atomic::{AtomicUsize, Ordering};

pub const ACT: usize = 12;
pub const CMD: usize = 6;
/// gyro, gravity, command, joint angle, joint speed, last action, gait clock.
pub const FRAME: usize = 3 + 3 + CMD + 12 + 12 + 12 + 2;
pub const HIST: usize = 5;
pub const OBS: usize = FRAME * HIST;
/// What only the simulator knows, for the critic: clean velocity, height, contacts, robot parameters,
/// and the position and heading error of a jump (walk: the mean velocity error).
pub const PRIV: usize = 3 + 1 + 4 + 5 + 4 + 3;
/// Reward terms reported for the log.
pub const TERMS: usize = 6;
pub const DEFAULT_Q: [f64; 12] = [-0.1, 0.8, -1.5, 0.1, 0.8, -1.5, -0.1, 1.0, -1.5, 0.1, 1.0, -1.5];
const DT: f64 = 0.004;
const SUB: usize = 5;
const TICK: f64 = DT * SUB as f64;
pub const KP: f64 = 25.0;
pub const KD: f64 = 0.6;
pub const SCALE: [f64; 3] = [0.15, 0.3, 0.3];
/// go1-core clamps the feed-forward torque; the motors themselves saturate here.
const TAU: [f64; 3] = [23.7, 23.7, 35.55];
/// Joint limits of go1-core.
const Q_MIN: [f64; 3] = [-0.80, -0.60, -2.70];
const Q_MAX: [f64; 3] = [0.80, 3.90, -0.92];
/// go1-core moves a joint target no faster than this, rad/s.
const RATE: f64 = 25.0;
const STAND_Z: f64 = 0.28;
const GAIT_HZ: f64 = 2.5;
const SWING: f64 = 0.08;
/// Lift of the feet without an order (command 5), m: flat ground, broken ground.
const LIFT: [f64; 2] = [0.04, 0.08];
/// The joint speeds of the robot arrive about 9 ms late: steps of the simulator kept for that.
const LATE: usize = 4;
const EPISODE: u32 = 1000;
/// Jump: crouch, push, flight, landing. The policy sees one turn of its clock in this time, s.
pub const JUMP_TIME: f64 = 1.2;
const CROUCH_TIME: f64 = 0.3;
const CROUCH_Z: f64 = 0.17;
const TAKEOFF_Z: f64 = 0.30;
const G: f64 = 9.81;
/// Get up: ticks per episode, and seconds the robot falls and lies with braked joints before it starts.
const RISE_EPISODE: u32 = 300;
const RISE_FALL: f64 = 1.0;
/// Two legs: body height when upright, and the pose of the legs there. The hind legs point along the body, the front legs are tucked.
const TWO_Z: f64 = 0.50;
/// Time in which the pose under the actions goes from four legs to two, s.
const REAR_TIME: f64 = 0.5;
/// Bend of the hip and knee that lifts a hind foot, rad.
const TWO_BEND: [f64; 2] = [0.45, -1.0];
const LOW_TIME: f64 = 2.;
/// A robot is up after it stood tall this long, s. One success and one failure change its help by this much.
const STOOD_TIME: f64 = 0.6;
const AID_STEP: [f64; 2] = [0.06, 0.08];
/// Joint stiffness and damping on two legs: one leg carries the whole robot, and with KP it sags 0.6 rad.
pub const TWO_KP: f64 = 45.;
pub const TWO_KD: f64 = 1.;
const TWO_Q: [f64; 12] = [0., 1.4, -2.0, 0., 1.4, -2.0, 0., 2.2, -1.4, 0., 2.2, -1.4];
/// Diagonal stand: the lifted front leg reaches forward, the lifted hind leg back. The other two keep the standing pose.
const DIAG_FRONT: [f64; 3] = [0., -0.4, -1.5];
const DIAG_HIND: [f64; 3] = [0., 2.2, -1.1];
/// Lift of the two feet that earns full pay, m.
const DIAG_LIFT: f64 = 0.12;
/// Legs in the air: right front and left hind when `side` is above 0, else the other pair.
fn diag_up(side: f64) -> [usize; 2] { if side > 0. { [0, 3] } else { [1, 2] } }
fn diag_q(side: f64) -> [f64; 12] {
    let (mut q, up) = (DEFAULT_Q, diag_up(side));
    q[3 * up[0]..3 * up[0] + 3].copy_from_slice(&DIAG_FRONT);
    q[3 * up[1]..3 * up[1] + 3].copy_from_slice(&DIAG_HIND);
    q
}
/// Joint damping of go1-core after a fault.
const KD_BRAKE: f64 = 3.0;

/// Body path of a jump of height `h` and length `d`: (height, forward, in flight) at time `s`.
fn jump_path(s: f64, h: f64, d: f64) -> (f64, f64, bool) {
    let up = (2. * G * h).sqrt();
    let (push, air) = (2. * (TAKEOFF_Z - CROUCH_Z) / up, 2. * up / G);
    let v = d / (push + air);
    let (a, b, c) = (CROUCH_TIME, CROUCH_TIME + push, CROUCH_TIME + push + air);
    if s <= 0. { (STAND_Z, 0., false) }
    else if s < a { (STAND_Z - (STAND_Z - CROUCH_Z) * (1. - (s / a * std::f64::consts::PI).cos()) / 2., 0., false) }
    else if s < b { let k = s - a; (CROUCH_Z + up / push * k * k / 2., v / push * k * k / 2., false) }
    else if s < c { let k = s - b; (TAKEOFF_Z + up * k - G * k * k / 2., v * push / 2. + v * k, true) }
    else { let k = ((s - c) / push).min(1.); (STAND_Z, v * push / 2. + v * air + v * push * (k - k * k / 2.), false) }
}

#[repr(C)]
#[derive(Clone, Copy)]
struct View {
    qpos: *mut f64, qvel: *mut f64, ctrl: *mut f64, geom_xpos: *mut f64, xfrc: *mut f64, time: *mut f64,
    friction: *mut f64, body_mass: *mut f64, damping: *mut f64, frictionloss: *mut f64,
    body_ipos: *mut f64, body_inertia: *mut f64, field: *mut f32,
    foot: [c_int; 4], trunk: c_int, ngeom: c_int,
}
extern "C" {
    fn gs_load(path: *const c_char, dt: f64, err: *mut c_char, n: c_int) -> *mut c_void;
    fn gs_copy(m: *const c_void) -> *mut c_void;
    fn gs_data(m: *const c_void) -> *mut c_void;
    fn gs_free(m: *mut c_void, d: *mut c_void);
    fn gs_step(m: *const c_void, d: *mut c_void);
    fn gs_reset(m: *const c_void, d: *mut c_void);
    fn gs_forward(m: *const c_void, d: *mut c_void);
    fn gs_view(m: *mut c_void, d: *mut c_void, v: *mut View) -> c_int;
    fn gs_field(m: *mut c_void, on: c_int);
    fn gs_self_contact(m: *mut c_void, on: c_int);
    fn gs_contacts(m: *const c_void, d: *const c_void, v: *const View) -> c_int;
}

/// xorshift64*: fast, one per robot, so results do not depend on the thread count.
pub(crate) struct Rng(u64);
impl Rng {
    fn unit(&mut self) -> f64 {
        self.0 ^= self.0 >> 12; self.0 ^= self.0 << 25; self.0 ^= self.0 >> 27;
        (self.0.wrapping_mul(0x2545F4914F6CDD1D) >> 11) as f64 / (1u64 << 53) as f64
    }
    fn range(&mut self, a: f64, b: f64) -> f64 { a + (b - a) * self.unit() }
}

struct Env {
    m: *mut c_void, d: *mut c_void, v: View, rng: Rng,
    base: Base,
    cmd: [f64; CMD], act: [f64; ACT], prev: [f64; ACT], prev2: [f64; ACT], dq: [f64; 12],
    target: [f64; 12], goal: [f64; 12], hist: [f32; OBS], phase: f64, t: u32, resample: u32, push: u32,
    strength: f64, kp: f64, kd: f64, delay: usize, mu: f64, mass: f64, feet: [[f64; 3]; 4],
    /// Jump task: seconds since the jump began (negative: waiting), and where it began (x, y, heading).
    jump: bool, clock: f64, from: [f64; 3],
    /// Walk task: velocity error (forward, side, turn), averaged over about one gait cycle.
    drift: [f64; 3],
    /// Get-up task.
    rise: bool,
    /// Two-leg task: command 3 above 0 means up on the hind legs, 0 means down on all four.
    two: bool,
    /// Diagonal stand: command 3 above 0 means two feet up, the sign of command 1 says which two.
    diag: bool,
    /// 0 to 1: how far the pose that actions are counted from has moved from DEFAULT_Q to TWO_Q.
    rear: f64,
    /// Time ordered up but not tall, s.
    low: f64,
    /// The way up from four legs: this robot's own help, 0 to 1. It goes down each time the robot gets up and up each time it fails.
    /// `pull`: the help that acts now. `climb`: this robot began low. `stood`: time it has stood tall, s.
    aid: f64, pull: f64, climb: bool, stood: f64,
    /// This robot's part of the help, and the highest lift of each hind foot in its last swing and in this one, m.
    /// Two-leg tasks: errors of the joint angles, rad, and of the measured gravity direction. Constant for one episode.
    zero: [f64; 12], lean: [f64; 2],
    hand: f64, help: f64, peak: [f64; 2], lift: [f64; 2],
    /// Joint speeds of the last steps, newest first, and how old the ones are that the policy sees.
    speeds: [[f64; 12]; LATE], late: usize,
    /// Per foot: speed up in the last tick, m/s, and whether it was down. And the last vertical speed of the body.
    foot_up: [f64; 4], was_down: [bool; 4], body_up: f64,
    /// Rough task: broken ground, and a load on the back.
    rough: bool, ground: Ground,
}
#[derive(Clone, Copy)]
struct Base { mass: f64, com: [f64; 3], inertia: [f64; 3] }
unsafe impl Send for Env {}

fn rotate_inv(q: &[f64], v: [f64; 3]) -> [f64; 3] {
    let (w, x, y, z) = (q[0], q[1], q[2], q[3]);
    let r = [[1. - 2. * (y * y + z * z), 2. * (x * y - w * z), 2. * (x * z + w * y)],
             [2. * (x * y + w * z), 1. - 2. * (x * x + z * z), 2. * (y * z - w * x)],
             [2. * (x * z - w * y), 2. * (y * z + w * x), 1. - 2. * (x * x + y * y)]];
    std::array::from_fn(|i| r[0][i] * v[0] + r[1][i] * v[1] + r[2][i] * v[2])
}
fn sq(x: f64) -> f64 { x * x }

/// Settings from the trainer. `task`: 0 walk, 1 jump (command 0 = length, command 3 = height, m), 2 get up, 3 walk on broken ground with a load, 4 walk on two legs, 5 stand on two diagonal legs. `random` scales every disturbance: 0 none, 1 full.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct Config { pub random: f64, pub speed: f64, pub fixed: c_int, pub cmd: [f64; CMD], pub task: c_int, pub help: f64 }

impl Env {
    unsafe fn new(master: *const c_void, seed: u64) -> Env {
        let m = gs_copy(master);
        let d = gs_data(m);
        assert!(!m.is_null() && !d.is_null(), "MuJoCo allocation failed");
        let mut v = std::mem::zeroed::<View>();
        assert_eq!(gs_view(m, d, &mut v), 0, "model has no Go1 feet or trunk");
        let t = v.trunk as usize;
        let base = Base { mass: *v.body_mass.add(t), com: std::array::from_fn(|i| *v.body_ipos.add(3 * t + i)), inertia: std::array::from_fn(|i| *v.body_inertia.add(3 * t + i)) };
        Env { m, d, v, rng: Rng(seed.wrapping_mul(0x9E3779B97F4A7C15) | 1), base, cmd: [0.; CMD], act: [0.; ACT], prev: [0.; ACT],
              prev2: [0.; ACT], dq: [0.; 12], target: DEFAULT_Q, goal: DEFAULT_Q, hist: [0.; OBS], phase: 0., t: 0, resample: 0, push: 0,
              strength: 1., kp: KP, kd: KD, delay: 0, mu: 0.8, mass: 0., feet: [[0.; 3]; 4],
              jump: false, clock: 0., from: [0.; 3], drift: [0.; 3], rise: false, two: false, diag: false, rear: 0., low: 0., aid: 1., pull: 0., climb: false, stood: 0., zero: [0.; 12], lean: [0.; 2], hand: 1., help: 0., peak: [0.; 2], lift: [0.; 2], speeds: [[0.; 12]; LATE], late: 0, foot_up: [0.; 4], was_down: [true; 4], body_up: 0., rough: false, ground: Ground::new() }
    }
    // MuJoCo owns this memory; it lives as long as the robot.
    unsafe fn q<'a>(&self) -> &'a mut [f64] { std::slice::from_raw_parts_mut(self.v.qpos, 19) }
    unsafe fn u<'a>(&self) -> &'a mut [f64] { std::slice::from_raw_parts_mut(self.v.qvel, 18) }
    /// Height of the ground under the body: mean of the centre and the four hips.
    unsafe fn floor(&self) -> f64 {
        if self.ground.flat { return 0.; }
        let (q, (s, c)) = (self.q(), self.heading().sin_cos());
        [(0., 0.), (0.19, 0.13), (0.19, -0.13), (-0.19, 0.13), (-0.19, -0.13)].iter()
            .map(|(a, b)| self.ground.at(q[0] + c * a - s * b, q[1] + s * a + c * b)).sum::<f64>() / 5.
    }
    /// The ground repeats: put a robot near the edge one tile back. Nothing under it changes.
    unsafe fn wrap(&mut self) {
        let q = self.q();
        for i in 0..2 {
            let by = if q[i] > PERIOD / 2. { -PERIOD } else if q[i] < -PERIOD / 2. { PERIOD } else { continue };
            q[i] += by;
            for f in &mut self.feet { f[i] += by; }
        }
    }
    unsafe fn foot(&self, i: usize) -> [f64; 3] { let p = self.v.geom_xpos.add(3 * self.v.foot[i] as usize); [*p, *p.add(1), *p.add(2)] }

    unsafe fn heading(&self) -> f64 { let q = self.q(); (2. * (q[3] * q[6] + q[4] * q[5])).atan2(1. - 2. * (q[5] * q[5] + q[6] * q[6])) }
    /// Forward, side and heading error against the jump path.
    unsafe fn jump_error(&self) -> [f64; 3] {
        let (q, x) = (self.q(), jump_path(self.clock, self.cmd[3], self.cmd[0]).1);
        let (dx, dy, (s, c)) = (q[0] - self.from[0], q[1] - self.from[1], self.from[2].sin_cos());
        let w = self.heading() - self.from[2];
        [c * dx + s * dy - x, c * dy - s * dx, w.sin().atan2(w.cos())]
    }
    unsafe fn command(&mut self, c: &Config) {
        self.jump = c.task == 1;
        self.two = c.task == 4;
        self.diag = c.task == 5;
        if self.diag {
            let r = &mut self.rng;
            self.resample = self.t + r.range(150., 400.) as u32;
            if c.fixed != 0 { self.cmd = c.cmd; return; }
            // The pair stays for the whole episode: a change goes over four feet.
            let side = if self.cmd[1] != 0. && self.t > 0 { self.cmd[1] } else if r.unit() < 0.5 { 1. } else { -1. };
            self.cmd = [0., side, 0., if self.rear > 0. && self.t == 0 || r.unit() < 0.7 { 0.2 } else { 0. }, 0., 0.];
            return;
        }
        if self.two {
            let r = &mut self.rng;
            self.resample = self.t + r.range(150., 400.) as u32;
            if c.fixed != 0 { self.cmd = c.cmd; return; }
            self.cmd = [r.range(-0.2, 0.4) * c.speed.min(1.), 0., r.range(-0.6, 0.6) * c.speed.min(1.), 0.2, 0., 0.];
            match r.unit() { x if x < 0.1 => self.cmd = [0.; CMD], x if x < 0.3 => self.cmd[..3].fill(0.), _ => {} }
            return;
        }
        if self.rise { self.cmd = [0.; CMD]; self.resample = u32::MAX; return; }
        if self.jump {
            let r = &mut self.rng;
            self.clock = -r.range(0.2, 0.8);
            self.resample = self.t + ((JUMP_TIME + 0.8 + r.range(0., 1.)) / TICK) as u32;
            self.cmd = if c.fixed != 0 { c.cmd } else { [r.range(0., 0.3 * c.speed.min(3.)), 0., 0., r.range(0.06, 0.08 + 0.06 * c.speed), 0., 0.] };
            if c.fixed == 0 && r.unit() < 0.2 { self.cmd[0] = 0.; }
            self.from = [self.q()[0], self.q()[1], self.heading()];
            return;
        }
        self.resample = self.t + self.rng.range(150., 400.) as u32;
        if c.fixed != 0 { self.cmd = c.cmd; if self.cmd[5] == 0. { self.cmd[5] = LIFT[self.rough as usize]; } return; }
        let flat = self.ground.flat;
        let r = &mut self.rng;
        let s = if self.rough { c.speed * 0.6 } else { c.speed };
        self.cmd = [r.range(-0.6 * s, s), r.range(-0.5, 0.5) * s.min(1.2), r.range(-1.2, 1.2), 0., 0., 0.];
        match r.unit() {
            x if x < 0.12 => self.cmd[..3].fill(0.),
            x if x < 0.35 => { self.cmd[1] = 0.; self.cmd[2] = 0.; }
            _ => {}
        }
        if r.unit() < 0.4 { self.cmd[3] = r.range(-0.08, 0.03); self.cmd[4] = r.range(-0.25, 0.25); }
        self.cmd[5] = if flat { r.range(0.03, 0.09) } else { r.range(0.06, 0.10) };
        if self.cmd[..3].iter().all(|x| x.abs() < 0.08) { self.cmd[..3].fill(0.); }
    }
    fn moving(&self) -> bool {
        // Two feet have no area to stand on: it always steps.
        if self.two { return self.cmd[3] > 0.; }
        if self.diag { return false; }
        if self.jump { return self.clock >= 0. && self.clock < JUMP_TIME; } self.cmd[..3].iter().any(|x| *x != 0.) }

    unsafe fn reset(&mut self, c: &Config) {
        let k = c.random;
        gs_reset(self.m, self.d);
        let r = &mut self.rng;
        self.mu = r.range(0.8 - 0.45 * k, 0.8 + 0.45 * k);
        for g in 0..self.v.ngeom as usize { *self.v.friction.add(3 * g) = self.mu; }
        // Twisting and rolling friction of the rubber feet, m. Rolling friction slows the robot at low speed.
        let (twist, roll) = (r.range(0.02 - 0.015 * k, 0.02 + 0.01 * k), r.range(0.01 - 0.009 * k, 0.01 + 0.004 * k));
        for f in self.v.foot { *self.v.friction.add(3 * f as usize + 1) = twist; *self.v.friction.add(3 * f as usize + 2) = roll; }
        // The robot is about 3 kg heavier than its model, and pushes weaker than ordered: this counts most in a jump.
        self.mass = if c.task == 3 { r.range(-0.5, 3. + 3. * k) } else if self.jump || c.task >= 4 { r.range(0.5, 4.) * k } else { r.range(-1.0, 2.5) * k };
        let t = self.v.trunk as usize;
        *self.v.body_mass.add(t) = self.base.mass + self.mass;
        if c.task == 3 {
            // The load sits on the back, not in the middle of the body. It moves the centre of mass and adds inertia.
            let at = [r.range(-0.10, 0.10), r.range(-0.04, 0.04), r.range(0.05, 0.16)];
            let (load, all) = (self.mass.max(0.), self.base.mass + self.mass);
            let arm: [f64; 3] = std::array::from_fn(|i| at[i] - self.base.com[i]);
            for i in 0..3 {
                *self.v.body_ipos.add(3 * t + i) = self.base.com[i] + arm[i] * load / all;
                let off = arm.iter().map(|a| a * a).sum::<f64>() - arm[i] * arm[i];
                *self.v.body_inertia.add(3 * t + i) = self.base.inertia[i] + off * load * self.base.mass / all;
            }
        }
        if c.task >= 4 {
            // On two legs small errors decide: the balance point, the joint zeros and the level of the IMU are never exact.
            let off = [r.range(-0.03, 0.03), r.range(-0.012, 0.012), r.range(-0.02, 0.03)];
            for i in 0..3 { *self.v.body_ipos.add(3 * t + i) = self.base.com[i] + off[i] * k; }
            self.zero = std::array::from_fn(|_| r.range(-0.04, 0.04) * k);
            self.lean = std::array::from_fn(|_| r.range(-0.035, 0.035) * k);
        }
        if (c.task == 3) != self.rough {
            self.rough = c.task == 3;
            if !self.rough {
                self.ground = Ground::new();
                for i in 0..3 { *self.v.body_ipos.add(3 * t + i) = self.base.com[i]; *self.v.body_inertia.add(3 * t + i) = self.base.inertia[i]; }
            }
            gs_field(self.m, self.rough as c_int);
        }
        if self.rough {
            self.ground.make(r, k);
            self.ground.write(std::slice::from_raw_parts_mut(self.v.field, ground::SIDE * ground::SIDE));
        }
        let (damp, loss) = (0.1 + r.range(0., 0.4) * k, 0.2 + r.range(-0.1, 0.3) * k);
        for i in 6..18 { *self.v.damping.add(i) = damp; *self.v.frictionloss.add(i) = loss; }
        self.strength = if self.jump || c.task >= 4 { r.range(1. - 0.25 * k, 1.) } else { r.range(1. - 0.12 * k, 1. + 0.08 * k) };
        let (kp, kd) = if c.task >= 4 { (TWO_KP, TWO_KD) } else { (KP, KD) };
        self.kp = kp * r.range(1. - 0.12 * k, 1. + 0.12 * k);
        self.kd = kd * r.range(1. - 0.2 * k, 1. + 0.2 * k);
        self.delay = 1 + (r.range(0., 3.) * k) as usize;
        self.late = (r.range(1., LATE as f64) * k.min(1.)) as usize;
        (self.speeds, self.foot_up, self.was_down, self.body_up) = ([[0.; 12]; LATE], [0.; 4], [true; 4], 0.);
        self.phase = if k > 0. { r.unit() } else { 0. };
        let yaw = r.range(-3.14, 3.14) * k;
        let mut joints: [f64; 12] = std::array::from_fn(|i| DEFAULT_Q[i] + r.range(-0.15, 0.15) * k);
        let vel: [f64; 6] = std::array::from_fn(|_| r.range(-0.3, 0.3) * k);
        let q = self.q();
        q[..7].copy_from_slice(&[0., 0., STAND_Z + 0.03, (yaw / 2.).cos(), 0., 0., (yaw / 2.).sin()]);
        q[7..].copy_from_slice(&joints);
        if self.rough {
            let r = &mut self.rng;
            (q[0], q[1]) = (r.range(-1.5, 1.5), r.range(-1.5, 1.5));
            let mut z = f64::MIN;
            for i in -3..=3 { for j in -3..=3 { z = z.max(self.ground.at(q[0] + 0.1 * i as f64, q[1] + 0.1 * j as f64)); } }
            q[2] += z;
        }
        self.u()[..6].copy_from_slice(&vel);
        if (c.task == 2) != self.rise { self.rise = c.task == 2; gs_self_contact(self.m, self.rise as c_int); }
        if self.rise {
            // Any attitude, any legs, then fall with the brake on.
            let r = &mut self.rng;
            let mut o: [f64; 4] = std::array::from_fn(|_| r.unit() + r.unit() + r.unit() - 1.5);
            if r.unit() < 0.2 { o = [1., 0., 0., 0.]; }
            let n = o.iter().map(|x| x * x).sum::<f64>().sqrt().max(1e-3);
            q[..7].copy_from_slice(&[0., 0., 0.45, o[0] / n, o[1] / n, o[2] / n, o[3] / n]);
            for i in 0..12 { q[7 + i] = r.range(Q_MIN[i % 3], [0.8, 2.6, -0.92][i % 3]); }
            for _ in 0..(RISE_FALL / DT) as usize {
                let u = self.u();
                for i in 0..12 { *self.v.ctrl.add(i) = (-KD_BRAKE * u[6 + i]).clamp(-TAU[i % 3], TAU[i % 3]); }
                gs_step(self.m, self.d);
            }
            joints = std::array::from_fn(|i| q[7 + i]);
        }
        (self.rear, self.low, self.peak, self.lift) = (0., 0., [0.; 2], [0.; 2]);
        // Some robots always practise with little help, so the policy never depends on it.
        if c.task >= 4 { self.hand = self.rng.unit().sqrt(); }
        // A quarter begins upright, a quarter on the way up, the rest on four legs.
        let begin = self.rng.unit();
        if c.task == 4 && begin < 0.5 {
            self.rear = if begin < 0.25 { 1. } else { self.rng.range(0.1, 1.) };
            let part = self.rear;
            // Often begin near the goal: a robot on four legs alone rarely finds it.
            let r = &mut self.rng;
            let a = (yaw / 2., -r.range(1.4, 1.6) * part / 2.);
            let (sy, cy, sp, cp) = (a.0.sin(), a.0.cos(), a.1.sin(), a.1.cos());
            joints = std::array::from_fn(|i| DEFAULT_Q[i] + part * (TWO_Q[i] - DEFAULT_Q[i]) + r.range(-0.15, 0.15));
            q[..7].copy_from_slice(&[0., 0., TWO_Z + 0.03, cy * cp, -sy * sp, cy * sp, sy * cp]);
            q[7..].copy_from_slice(&joints);
            // The lowest foot just above the ground.
            gs_forward(self.m, self.d);
            q[2] += 0.03 - (0..4).map(|i| self.foot(i)[2]).fold(f64::MAX, f64::min);
        }
        (self.climb, self.stood) = (self.rear < 0.5, 0.);
        if c.task == 5 {
            // The order first: the start pose depends on the pair.
            self.t = 0;
            if self.rng.unit() < 0.5 { self.rear = 1.; }
            self.command(c);
            if self.rear > 0. {
                let to = diag_q(self.cmd[1]);
                joints = std::array::from_fn(|i| to[i] + self.rng.range(-0.1, 0.1) * k);
                q[2] = STAND_Z + 0.01;
                q[7..].copy_from_slice(&joints);
            } else {
                // The heavy robot sags on its soft standing legs, more at the back.
                let sag = (self.rng.range(0., 0.35) * k, self.rng.range(0., 0.6) * k);
                for leg in 0..4 {
                    let by = if leg < 2 { sag.0 } else { sag.1 };
                    joints[3 * leg + 1] += 0.4 * by;
                    joints[3 * leg + 2] -= by;
                }
                q[7..].copy_from_slice(&joints);
                gs_forward(self.m, self.d);
                q[2] += 0.025 - (0..4).map(|i| self.foot(i)[2]).fold(f64::MAX, f64::min);
            }
        }
        gs_forward(self.m, self.d);
        (self.act, self.prev, self.prev2, self.dq, self.drift) = ([0.; ACT], [0.; ACT], [0.; ACT], [0.; 12], [0.; 3]);
        (self.target, self.goal) = (joints, joints);
        self.feet = std::array::from_fn(|i| self.foot(i));
        self.t = 0;
        self.push = self.rng.range(100., 400.) as u32;
        if !self.diag { self.command(c); }
        self.observe(k);
        for h in 1..HIST { self.hist.copy_within(0..FRAME, h * FRAME); }
    }

    /// Newest frame first.
    unsafe fn observe(&mut self, k: f64) {
        self.hist.copy_within(0..OBS - FRAME, FRAME);
        let (q, u) = (self.q(), self.u());
        let g = rotate_inv(&q[3..7], [0., 0., -1.]);
        let mut o = [0f64; FRAME];
        let moving = self.moving();
        let r = &mut self.rng;
        for i in 0..3 {
            o[i] = (u[3 + i] + r.range(-0.2, 0.2) * k) * 0.25;
            o[3 + i] = g[i] + if i < 2 { self.lean[i] } else { 0. } + r.range(-0.04, 0.04) * k;
        }
        if !self.jump || moving { for i in 0..CMD { o[6 + i] = self.cmd[i] * [1., 1., 1., 5., 2., 10.][i]; } }
        for i in 0..12 {
            o[12 + i] = q[7 + i] + self.zero[i] - DEFAULT_Q[i] + r.range(-0.015, 0.015) * k;
            o[24 + i] = (self.speeds[self.late][i] + r.range(-1.2, 1.2) * k) * 0.05;
            o[36 + i] = self.act[i];
        }
        if self.moving() {
            let a = if self.jump { self.clock / JUMP_TIME } else { self.phase } * std::f64::consts::TAU;
            o[48] = a.sin();
            o[49] = a.cos();
        }
        for (h, x) in self.hist.iter_mut().zip(o) { *h = x as f32; }
    }

    unsafe fn step(&mut self, a: &[f32], c: &Config, terms: &mut [f32]) -> (f32, u8) {
        self.help = c.help;
        self.prev2 = self.prev;
        self.prev = self.act;
        for i in 0..ACT { self.act[i] = if a[i].is_finite() { (a[i] as f64).clamp(-6., 6.) } else { 0. }; }
        let to = if self.two && self.moving() || self.diag && self.cmd[3] > 0. { 1. } else { 0. };
        self.rear += (to - self.rear).clamp(-TICK / REAR_TIME, TICK / REAR_TIME);
        // On two legs the hind legs lift in turn by themselves; the policy corrects. By chance alone it never finds a step.
        let mut bend = [0.; 12];
        if self.two { for (leg, half) in [(2, 0.), (3, 0.5)] {
            let p = (self.phase + half) % 1.;
            let b = if p > 0.55 { sq(((p - 0.55) / 0.45 * std::f64::consts::PI).sin()) } else { 0. };
            (bend[3 * leg + 1], bend[3 * leg + 2]) = (TWO_BEND[0] * b, TWO_BEND[1] * b);
        } }
        let high = if self.diag { diag_q(self.cmd[1]) } else { TWO_Q };
        let next: [f64; 12] = std::array::from_fn(|i| (DEFAULT_Q[i] + self.rear * (high[i] - DEFAULT_Q[i] + bend[i]) + SCALE[i % 3] * self.act[i]).clamp(Q_MIN[i % 3], Q_MAX[i % 3]));
        // Only in training, and only until the robot is up.
        self.pull = if self.two && c.fixed == 0 && self.moving() && self.climb && self.stood < STOOD_TIME { self.aid } else { 0. };
        let (mut tau2, mut power) = (0., 0.);
        for s in 0..SUB {
            if s == self.delay { self.goal = next; }
            for i in 0..12 { self.target[i] += (self.goal[i] - self.target[i]).clamp(-RATE * DT, RATE * DT); }
            let (q, u) = (self.q(), self.u());
            for i in 0..12 {
                // The available torque falls near the top joint speed (about 30 rad/s; the calf has a lower gear).
                let top = TAU[i % 3] * ((38. - u[6 + i].abs()) / 16.).clamp(0., 1.);
                let t = (self.strength * (self.kp * (self.target[i] - q[7 + i] - self.zero[i]) - self.kd * u[6 + i])).clamp(-top, top);
                *self.v.ctrl.add(i) = t;
                tau2 += t * t / SUB as f64;
                power += (t * u[6 + i]).max(0.) / SUB as f64;
            }
            if self.rear > 0. && c.help > 0. {
                // A hand that turns the body upright. Training takes it away step by step.
                let g = rotate_inv(&self.q()[3..7], [0., 0., -1.]);
                let k = c.help * self.hand * self.rear * DT;
                let u = self.u();
                if self.diag {
                    u[3] += k * (60. * g[1] - 12. * u[3]);
                    u[4] += k * (-60. * g[0] - 12. * u[4]);
                } else {
                    u[4] += k * (60. * g[2] - 12. * u[4]);
                    u[5] += k * (-60. * g[1] - 12. * u[5]);
                }
            }
            if self.pull > 0. {
                // Turns the nose up and carries part of the weight.
                let g = rotate_inv(&self.q()[3..7], [0., 0., -1.]);
                let (low, k) = (self.q()[2] < TWO_Z, self.pull * DT);
                let u = self.u();
                u[4] += k * (120. * g[2] - 12. * u[4]);
                u[5] += k * (-60. * g[1] - 12. * u[5]);
                if low { u[2] += k * 8.; }
            }
            gs_step(self.m, self.d);
            self.speeds.copy_within(0..LATE - 1, 1);
            let u = self.u();
            self.speeds[0].copy_from_slice(&u[6..]);
        }
        self.goal = next;
        self.t += 1;
        let floor = self.floor();
        self.clock += TICK;
        if !self.rise && self.moving() { self.phase = (self.phase + GAIT_HZ * TICK) % 1.; }

        let (q, u) = (self.q(), self.u());
        let finite = q.iter().chain(u.iter()).all(|x| x.is_finite());
        let g = rotate_inv(&q[3..7], [0., 0., -1.]);
        let v = rotate_inv(&q[3..7], [u[0], u[1], u[2]]);
        let bits = gs_contacts(self.m, self.d, &self.v);
        // Four legs are no place to hide from the order to stand on two.
        let pair = diag_up(self.cmd[1]);
        let touching = pair.iter().any(|i| bits >> i & 1 == 1);
        self.low = if self.diag && self.cmd[3] > 0. && touching { self.low + TICK } else if self.two && self.moving() && (q[2] < 0.38 || bits & 3 != 0) { self.low + TICK } else { 0. };
        let fell = !finite || self.low > LOW_TIME || if self.two { bits & 16 != 0 || g[2] > 0.5 || g[0] > 0.5 || g[1].abs() > 0.6 || q[2] < 0.13 }
            else { !self.rise && (g[2] > -0.6 || q[2] - floor < 0.13) };

        if self.two {
            if !self.moving() { (self.climb, self.stood) = (true, 0.); }
            else if self.climb && self.stood < STOOD_TIME {
                self.stood = if g[0] < -0.8 && self.low == 0. { self.stood + TICK } else { 0. };
                if self.stood >= STOOD_TIME { self.aid = (self.aid - AID_STEP[0]).max(0.); }
                else if fell { self.aid = (self.aid + AID_STEP[1]).min(1.); }
            }
        }

        let track = (-(sq(self.cmd[0] - v[0]) + sq(self.cmd[1] - v[1])) / 0.2).exp();
        let turn = (-sq(self.cmd[2] - u[5]) / 0.15).exp();
        for (m, e) in self.drift.iter_mut().zip([v[0] - self.cmd[0], v[1] - self.cmd[1], u[5] - self.cmd[2]]) { *m += (e - *m) * TICK * GAIT_HZ; }
        // The wide reward above hardly sees a steady error of 0.05 m/s. This one does.
        let exact = (-(sq(self.drift[0]) + sq(self.drift[1]) + 0.3 * sq(self.drift[2])) / 0.004).exp();
        let tilt = sq(g[0] - self.cmd[4].sin()) + sq(g[1]);
        let height = sq(q[2] - floor - STAND_Z - self.cmd[3]).min(if self.ground.flat { 1. } else { 0.01 });
        // Trot clock: FR and RL together, FL and RR half a period later. A foot goes up and comes down without speed at the ground.
        let (mut gait, mut slip, mut hit) = (0., 0., 0.);
        let swing = if self.cmd[5] > 0. { self.cmd[5] } else { SWING };
        for i in 0..4 {
            let f = self.foot(i);
            let speed = (sq(f[0] - self.feet[i][0]) + sq(f[1] - self.feet[i][1])).sqrt() / TICK;
            let (up, down) = ((f[2] - self.feet[i][2]) / TICK, bits >> i & 1 == 1);
            self.feet[i] = f;
            if down && !self.was_down[i] { hit += sq(up.min(self.foot_up[i]).clamp(-2., 0.)); }
            (self.foot_up[i], self.was_down[i]) = (up, down);
            let p = (self.phase + if i == 0 || i == 3 { 0. } else { 0.5 }) % 1.;
            let want = if self.moving() && p > 0.5 { swing * sq(((p - 0.5) * std::f64::consts::TAU).sin()) } else { 0. };
            let lift = (f[2] - 0.023 - if self.ground.flat { 0. } else { self.ground.top(f[0], f[1], 0.06) }).max(0.);
            gait += (if self.moving() && p > 0.5 { (1. - 1.5 * (lift - want).abs() / swing).max(-0.5) } else if down { 1. } else { 0. }) / 4.;
            if down { slip += speed.min(3.); }
        }
        let (mut rate, mut jerk, mut acc, mut pose) = (0., 0., 0., 0.);
        for i in 0..12 {
            rate += sq(self.act[i] - self.prev[i]);
            jerk += sq(self.act[i] - 2. * self.prev[i] + self.prev2[i]);
            acc += sq((u[6 + i] - self.dq[i]) / TICK);
            pose += sq(q[7 + i] - DEFAULT_Q[i]) * if i % 3 == 0 { 1. } else { 0.1 };
            self.dq[i] = u[6 + i];
        }
        let bump = sq(((u[2] - self.body_up) / TICK).clamp(-15., 15.));
        self.body_up = u[2];
        let still = if self.moving() { 0. } else { u[6..].iter().map(|x| x.abs()).sum::<f64>() * 0.02 };
        let cost = 1.0 * sq(v[2]) + 0.05 * (sq(u[3]) + sq(u[4])) + if self.ground.flat { 4. } else { 1.5 } * tilt + 90. * height + 1.5e-4 * tau2 + 5e-4 * power
            + 0.02 * rate + 0.01 * jerk + 1e-7 * acc + 1.5 * hit + 0.01 * bump + 0.25 * pose + 0.08 * slip + still + if bits & 16 != 0 { 1. } else { 0. };
        let mut rew = 1.5 * track + 1.0 * turn + 1.0 * exact + 1.5 * gait - cost.min(4.);
        let mut out = [track, turn, gait, -cost.min(4.), power, (v[0] - self.cmd[0]).abs()];
        if self.jump {
            let (z, _, air) = jump_path(self.clock, self.cmd[3], self.cmd[0]);
            let e = self.jump_error();
            let rise = (-sq(q[2] - z) / 0.004).exp();
            // Two widths: the narrow one alone pays nothing for coming closer to a far goal, and the robot then jumps on the spot.
            let off = sq(e[0]) + sq(e[1]);
            let place = (0.5 * (-off / 0.02).exp() + 0.5 * (-off / 0.25).exp()) * (-sq(e[2]) / 0.1).exp();
            // Feet follow the plan: all down, or all up and pulled in under the body.
            let feet = (0..4).map(|i| {
                let down = bits >> i & 1 == 1;
                if !air { if down { 1. } else { 0. } }
                else if down { 0. } else { 0.6 + 0.4 * ((self.foot(i)[2] - 0.023) / (z - TAKEOFF_Z + 0.05)).clamp(0., 1.) }
            }).sum::<f64>() / 4.;
            let rest = !self.moving();
            let still = if rest { u[6..].iter().map(|x| x.abs()).sum::<f64>() * 0.02 + 2. * (sq(v[0]) + sq(v[1])) } else { 0. };
            let cost = 0.05 * (sq(u[3]) + sq(u[4])) + 5. * tilt + 1.0e-4 * tau2 + 0.01 * rate + 0.005 * jerk + 5e-8 * acc
                + if rest { 0.8 } else { 0.1 } * pose + 0.08 * slip + still + if bits & 16 != 0 { 1. } else { 0. };
            rew = 2.0 * rise + 2.0 * place + 1.5 * feet - cost.min(4.);
            out = [rise, place, feet, -cost.min(4.), power, e[0].abs()];
        }
        if self.rise {
            // Linear, so the first part of a roll from the back pays as much as the last.
            let turned = (1. - g[2]) / 2.;
            let up = sq(turned);
            let high = up * ((q[2] - 0.08) / (STAND_Z - 0.08)).clamp(0., 1.);
            let near = up * (-(0..12).map(|i| sq(q[7 + i] - DEFAULT_Q[i])).sum::<f64>() / 1.5).exp();
            let feet = up * (bits & 15).count_ones() as f64 / 4.;
            let fast = u[6..].iter().map(|x| sq((x.abs() - 10.).max(0.))).sum::<f64>();
            // Quiet once it stands: the walking policy takes over from there.
            let calm = near * u[6..].iter().map(|x| x.abs()).sum::<f64>() * 0.03;
            let cost = 3.0e-5 * tau2 + 0.003 * rate + 0.0015 * jerk + 1e-8 * acc + 0.01 * fast + calm + 0.3 * up * (bits >> 4 & 1) as f64;
            rew = 2.0 * turned + 1.5 * high + 2.0 * near + 0.5 * feet - cost.min(3.);
            out = [up, high, near, -cost.min(3.), power, (q[2] - STAND_Z).abs()];
        }
        if self.two {
            // Heading from the left axis of the body: it stays level when the nose goes up.
            let left = rotate_inv(&[q[3], -q[4], -q[5], -q[6]], [0., 1., 0.]);
            let n = left[0].hypot(left[1]).max(1e-3);
            let (ahead, side) = ((left[1] * u[0] - left[0] * u[1]) / n, (left[0] * u[0] + left[1] * u[1]) / n);
            let spin = -(g[0] * u[3] + g[1] * u[4] + g[2] * u[5]);
            let level = (-sq(g[1]) / 0.05).exp();
            let base = 1.0e-4 * tau2 + 5e-4 * power + 0.012 * rate + 0.006 * jerk + 5e-8 * acc;
            if self.cmd[3] > 0. {
                let up = sq((1. - g[0]) / 2.);
                let high = ((q[2] - STAND_Z) / (TWO_Z - STAND_Z)).clamp(0., 1.);
                let free = (0..2).filter(|i| bits >> i & 1 == 0).count() as f64 / 2.;
                // Sitting with the nose up on four feet is not standing on two: only tall with the front feet in the air counts.
                let tall = up * level * high * free;
                let ready = if g[0] < -0.8 && high > 0.5 && free > 0. { 1. } else { 0. };
                let track = ready * (-(sq(self.cmd[0] - ahead) + sq(side)) / 0.03).exp();
                let turn = ready * (-sq(self.cmd[2] - spin) / 0.1).exp();
                // Each foot is paid for its own swing, and the worse foot sets most of the pay: a limp must not pay.
                let mut now = 0.;
                for i in 0..2 {
                    let p = (self.phase + 0.5 * i as f64) % 1.;
                    let lift = (self.foot(2 + i)[2] - 0.023).max(0.);
                    let down = bits >> (2 + i) & 1 == 1;
                    if p > 0.55 { self.lift[i] = self.lift[i].max(lift); now += (lift / (0.6 * SWING)).min(1.); }
                    else {
                        if self.lift[i] > 0. || p < GAIT_HZ * TICK { self.peak[i] = self.lift[i]; self.lift[i] = 0.; }
                        if !down { now -= 0.5; }
                    }
                }
                let worse = (self.peak[0].min(self.peak[1]) / (0.6 * SWING)).min(1.);
                let step = ready * (0.3 * now.max(-1.) + 0.7 * worse);
                let tuck = (0..6).map(|i| sq(q[7 + i] - TWO_Q[i])).sum::<f64>() * 0.15 + (6..12).step_by(3).map(|i| sq(q[7 + i])).sum::<f64>();
                let cost = base + 0.03 * (sq(u[3]) + sq(u[4])) + 0.3 * sq(u[2]) + 0.08 * slip + tuck * ready;
                rew = 0.5 * up * level + 0.5 * high * up + 3.0 * tall + 1.0 * track + 0.6 * turn + 3.0 * step - cost.min(3.);
                out = [tall, track, step, -cost.min(3.), power, self.aid];
            } else {
                // Down again: softly onto the front feet, then still.
                let flat = (-tilt / 0.3).exp();
                let near = flat * (-(0..12).map(|i| sq(q[7 + i] - DEFAULT_Q[i])).sum::<f64>() / 1.5).exp();
                let cost = base + 0.1 * sq(u[2]) + 0.03 * (sq(u[3]) + sq(u[4])) + 0.5 * sq((u[4].abs() - 2.5).max(0.)) + near * u[6..].iter().map(|x| x.abs()).sum::<f64>() * 0.02;
                rew = 2.0 * flat + 2.0 * near + 1.0 * flat * (bits & 15).count_ones() as f64 / 4. - cost.min(3.);
                out = [flat, near, 1., -cost.min(3.), power, 0.];
            }
        }
        if self.diag {
            let base = 1.0e-4 * tau2 + 5e-4 * power + 0.012 * rate + 0.006 * jerk + 5e-8 * acc + if bits & 16 != 0 { 1. } else { 0. };
            let flat = (-(sq(g[0]) + sq(g[1])) / 0.05).exp();
            let tall = (-sq(q[2] - STAND_Z) / 0.003).exp();
            let calm = (-(sq(v[0]) + sq(v[1]) + 0.2 * sq(u[5])) / 0.05).exp();
            let to = if self.cmd[3] > 0. { high } else { DEFAULT_Q };
            let near = (-(0..12).map(|i| sq(q[7 + i] - to[i])).sum::<f64>() / 1.5).exp();
            let cost = base + 0.03 * (sq(u[3]) + sq(u[4])) + 0.3 * sq(u[2]) + 0.1 * slip;
            if self.cmd[3] > 0. {
                // The lower of the two feet sets the pay, and only while the other two carry the robot.
                let lift = pair.iter().map(|&i| self.foot(i)[2] - 0.023).fold(1., f64::min);
                let hold = (0..4).filter(|i| !pair.contains(i) && bits >> i & 1 == 1).count() as f64 / 2.;
                let up = if touching { 0. } else { (lift / DIAG_LIFT).clamp(0., 1.) * hold };
                rew = 0.5 * flat + 0.5 * tall + 4.0 * up * flat + 1.0 * up * calm + 1.0 * up * near - cost.min(3.);
                out = [up * flat, calm, up, -cost.min(3.), power, v[0].hypot(v[1])];
            } else {
                let still = near * u[6..].iter().map(|x| x.abs()).sum::<f64>() * 0.02;
                rew = 2.0 * flat + 2.0 * near + 1.0 * calm + 1.0 * (bits & 15).count_ones() as f64 / 4. - (cost + still).min(3.);
                out = [flat, calm, 1., -cost.min(3.), power, v[0].hypot(v[1])];
            }
        }
        if !finite { rew = 0.; }
        if fell { rew -= if self.two || self.diag { 60. } else { 100. }; }
        for (o, x) in terms.iter_mut().zip(out) { *o = if x.is_finite() { x as f32 } else { 0. }; }

        let timeout = self.t >= if self.rise { RISE_EPISODE } else { EPISODE };
        if !fell && !timeout {
            if self.t >= self.resample { self.command(c); }
            if self.t >= self.push && c.random > 0. {
                self.push = self.t + self.rng.range(150., 400.) as u32;
                let k = c.random;
                let kick: [f64; 3] = std::array::from_fn(|_| self.rng.range(-1.0, 1.0) * k);
                let u = self.u();
                u[0] += kick[0]; u[1] += kick[1]; u[5] += kick[2];
            }
            if self.rough { self.wrap(); }
            self.observe(c.random);
        }
        ((rew * TICK) as f32, if fell { 1 } else if timeout { 2 } else { 0 })
    }

    unsafe fn privileged(&self, o: &mut [f32]) {
        let (q, u) = (self.q(), self.u());
        let v = rotate_inv(&q[3..7], [u[0], u[1], u[2]]);
        let bits = gs_contacts(self.m, self.d, &self.v);
        let mut p = [0f64; PRIV];
        p[..3].copy_from_slice(&v);
        p[3] = (q[2] - self.floor() - STAND_Z) * 5.;
        for i in 0..4 { let f = self.foot(i); p[4 + i] = (bits >> i & 1) as f64; p[13 + i] = (f[2] - 0.023 - self.ground.at(f[0], f[1])) * 10.; }
        p[8..13].copy_from_slice(&[self.mu - 0.8, self.mass * 0.3, (self.strength - 1.) * 5., self.delay as f64 - 2., (self.kp / if self.two || self.diag { TWO_KP } else { KP } - 1.) * 5.]);
        if self.jump { let e = self.jump_error(); for i in 0..3 { p[17 + i] = e[i] * 5.; } }
        else if self.two || self.diag { p[17..].copy_from_slice(&[(self.help * self.hand + self.pull) * 3., self.rear, self.peak[0].min(self.peak[1]) * 20.]); }
        else if !self.rise { for i in 0..3 { p[17 + i] = self.drift[i] * 5.; } }
        for (o, x) in o.iter_mut().zip(p) { *o = if x.is_finite() { x.clamp(-20., 20.) as f32 } else { 0. }; }
    }
}
impl Drop for Env { fn drop(&mut self) { unsafe { gs_free(self.m, self.d) } } }

pub struct Sim { envs: Vec<Env>, threads: usize, pub cfg: Config }

#[derive(Clone, Copy)]
struct Out { envs: *mut Env, act: *const f32, obs: *mut f32, priv_: *mut f32, last: *mut f32, rew: *mut f32, done: *mut u8, terms: *mut f32 }
unsafe impl Send for Out {}
unsafe impl Sync for Out {}

impl Sim {
    /// Workers take small groups, so fast and slow cores finish together.
    fn each(&self, f: impl Fn(usize) + Sync) {
        let (n, next) = (self.envs.len(), AtomicUsize::new(0));
        let work = || loop {
            let i = next.fetch_add(8, Ordering::Relaxed);
            if i >= n { break; }
            for k in i..(i + 8).min(n) { f(k); }
        };
        std::thread::scope(|s| { for _ in 1..self.threads { s.spawn(work); } work(); });
    }
}

/// # Safety
/// `path` and `err` are valid C strings; `err` has 512 bytes.
#[no_mangle]
pub unsafe extern "C" fn go1_new(path: *const c_char, n: c_int, threads: c_int, seed: u64, cfg: *const Config, err: *mut c_char) -> *mut Sim {
    let m = gs_load(path, DT, err, 512);
    if m.is_null() { return std::ptr::null_mut(); }
    let envs = (0..n as u64).map(|i| Env::new(m, seed.wrapping_mul(1_000_003) + i + 1)).collect();
    let d = gs_data(m);
    gs_free(m, d);
    Box::into_raw(Box::new(Sim { envs, threads: threads.max(1) as usize, cfg: *cfg }))
}
/// # Safety
/// `s` comes from `go1_new` and is not used again.
#[no_mangle]
pub unsafe extern "C" fn go1_free(s: *mut Sim) { drop(Box::from_raw(s)); }
/// # Safety
/// `s` comes from `go1_new`.
#[no_mangle]
pub unsafe extern "C" fn go1_config(s: *mut Sim, cfg: *const Config) { (*s).cfg = *cfg; }
#[no_mangle]
pub extern "C" fn go1_sizes(out: &mut [c_int; 4]) { *out = [OBS as c_int, PRIV as c_int, ACT as c_int, TERMS as c_int]; }

/// # Safety
/// Arrays hold one row per robot.
#[no_mangle]
pub unsafe extern "C" fn go1_reset(s: *mut Sim, obs: *mut f32, priv_: *mut f32) {
    let s = &mut *s;
    let o = Out { envs: s.envs.as_mut_ptr(), act: std::ptr::null(), obs, priv_, last: std::ptr::null_mut(), rew: std::ptr::null_mut(), done: std::ptr::null_mut(), terms: std::ptr::null_mut() };
    let cfg = s.cfg;
    s.each(|i| { let o = o; let e = &mut *o.envs.add(i); e.reset(&cfg); write(e, &o, i); });
}
unsafe fn write(e: &Env, o: &Out, i: usize) {
    std::ptr::copy_nonoverlapping(e.hist.as_ptr(), o.obs.add(i * OBS), OBS);
    e.privileged(std::slice::from_raw_parts_mut(o.priv_.add(i * PRIV), PRIV));
}

/// One policy tick for all robots. A finished robot restarts; `last` keeps its final privileged row.
/// `done`: 0 running, 1 fell, 2 time limit.
/// # Safety
/// Arrays hold one row per robot.
#[no_mangle]
pub unsafe extern "C" fn go1_step(s: *mut Sim, act: *const f32, obs: *mut f32, priv_: *mut f32, last: *mut f32, rew: *mut f32, done: *mut u8, terms: *mut f32) {
    let s = &mut *s;
    let o = Out { envs: s.envs.as_mut_ptr(), act, obs, priv_, last, rew, done, terms };
    let cfg = s.cfg;
    s.each(|i| {
        let o = o;
        let e = &mut *o.envs.add(i);
        let a = std::slice::from_raw_parts(o.act.add(i * ACT), ACT);
        let (r, d) = e.step(a, &cfg, std::slice::from_raw_parts_mut(o.terms.add(i * TERMS), TERMS));
        *o.rew.add(i) = r;
        *o.done.add(i) = d;
        e.privileged(std::slice::from_raw_parts_mut(o.last.add(i * PRIV), PRIV));
        if d != 0 { e.reset(&cfg); }
        write(e, &o, i);
    });
}
/// Position, quaternion and velocity of one robot, for evaluation.
/// # Safety
/// `out` holds 13 values.
#[no_mangle]
pub unsafe extern "C" fn go1_pose(s: *const Sim, i: c_int, out: *mut f64) {
    let e = &(&*s).envs[i as usize];
    std::ptr::copy_nonoverlapping(e.v.qpos, out, 7);
    std::ptr::copy_nonoverlapping(e.v.qvel, out.add(7), 6);
}

pub fn open(path: &str, n: usize, threads: usize, seed: u64, cfg: Config) -> Result<*mut Sim, String> {
    let (p, mut err) = (CString::new(path).unwrap(), [0 as c_char; 512]);
    let s = unsafe { go1_new(p.as_ptr(), n as c_int, threads as c_int, seed, &cfg, err.as_mut_ptr()) };
    if s.is_null() { Err(unsafe { CStr::from_ptr(err.as_ptr()) }.to_string_lossy().into()) } else { Ok(s) }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn jump_path_is_continuous_and_reaches_the_command() {
        for (h, d) in [(0.06, 0.), (0.15, 0.4), (0.2, 0.6)] {
            let (mut last, mut top) = (jump_path(0., h, d), 0f64);
            for i in 1..=1200 {
                let p = jump_path(i as f64 * 1e-3, h, d);
                // Touchdown is allowed to drop from the take-off height to the standing height.
                assert!((p.0 - last.0).abs() < 0.025 && (p.1 - last.1).abs() < 0.005, "{h} {d} {i}");
                top = top.max(p.0);
                last = p;
            }
            assert!((top - TAKEOFF_Z - h).abs() < 1e-3 && (last.1 - d).abs() < 1e-6, "{top} {last:?}");
        }
    }
}
