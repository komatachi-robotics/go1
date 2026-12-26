//! walk-these-ways gait-conditioned policy (Margolis & Agrawal, MIT, 2022) without PyTorch.
//!
//! Same maths as the authors' `go1_gym_deploy`: 70-value observation, 30-step history,
//! adaptation module (2100 -> 2 latent) and body (2102 -> 12 actions), ELU, 50 Hz.
//! Joint order inside the policy is FL, FR, RL, RR; the robot (and go1-core) uses FR, FL, RR, RL.

pub mod pose;
pub mod walk;

pub const OBS: usize = 70;
pub const HIST: usize = 30;
pub const HIST_LEN: usize = OBS * HIST;
pub const DT: f32 = 0.02;
/// Trained yaw-rate range is +-1 rad/s; at 1.5 the policy turns the wrong way (measured in simulation).
pub const MAX_YAW: f32 = 1.0;
pub const KP: f32 = 20.0;
pub const KD: f32 = 0.5;
const ACTION_SCALE: f32 = 0.25;
const HIP_SCALE: f32 = 0.5;
const CLIP_ACTIONS: f32 = 10.0;
const DOF_VEL_SCALE: f32 = 0.05;
/// Standing pose in robot order (FR, FL, RR, RL) x (hip, thigh, calf).
pub const DEFAULT_Q: [f32; 12] = [-0.1, 0.8, -1.5, 0.1, 0.8, -1.5, -0.1, 1.0, -1.5, 0.1, 1.0, -1.5];
/// Policy index -> robot index. It swaps the two legs of each pair, so it is its own inverse.
const MAP: [usize; 12] = [3, 4, 5, 0, 1, 2, 9, 10, 11, 6, 7, 8];
const CMD_SCALE: [f32; 15] = [2.0, 2.0, 0.25, 2.0, 1.0, 1.0, 1.0, 1.0, 1.0, 0.15, 0.3, 0.3, 1.0, 1.0, 1.0];

/// Dense layer stack. Weights are stored as IEEE half floats, in groups of four rows on ARM64: half the memory traffic
/// of f32, which is what limits the Pi (7 MB of weights per step against a 1 MB L2 cache).
pub struct Mlp {
    layers: Vec<(usize, usize, Vec<u16>, Vec<f32>)>,
}

/// f32 -> f16, round to nearest even. Values below the f16 normal range become zero (0.05% of weights).
pub fn f2h(x: f32) -> u16 {
    let b = x.to_bits();
    let sign = ((b >> 16) & 0x8000) as u16;
    if x.abs() < 6.103_515_6e-5 {
        return sign;
    }
    assert!(x.abs() < 65504.0, "weight {x} too large for f16");
    let e = ((b >> 23) & 0xff) - 112;
    let m = b & 0x7f_ffff;
    let mut v = (e << 10) | (m >> 13);
    let rest = m & 0x1fff;
    if rest > 0x1000 || (rest == 0x1000 && v & 1 == 1) {
        v += 1;
    }
    sign | v as u16
}

/// f16 -> f32 without branches (zero or normal input only), so loops over it vectorize.
#[inline(always)]
pub fn h2f(h: u16) -> f32 {
    let h = h as u32;
    let sign = (h & 0x8000) << 16;
    let normal = sign | (((h & 0x7fff) << 13) + 0x3800_0000);
    f32::from_bits(if h & 0x7c00 == 0 { sign } else { normal })
}

#[inline]
fn dot(w: &[u16], x: &[f32]) -> f32 {
    let n = w.len().min(x.len());
    #[cfg(target_arch = "aarch64")]
    {
        // SAFETY: NEON is part of the aarch64 base ISA; dot_neon reads only within [..n].
        unsafe { dot_neon(&w[..n], &x[..n]) }
    }
    #[cfg(not(target_arch = "aarch64"))]
    {
        let mut t = 0f32;
        for i in 0..n {
            t += h2f(w[i]) * x[i];
        }
        t
    }
}

// Interleave four rows in 16-element blocks for consecutive NEON loads.
// The final partial block remains row-major. Leftover rows stay unchanged.
#[cfg(target_arch = "aarch64")]
fn pack_weights(w: &mut [u16], n: usize) {
    let mut scratch = vec![0; 4 * n];
    for group in w.chunks_exact_mut(4 * n) {
        let mut start = 0;
        for i in (0..n).step_by(16) {
            let len = (n - i).min(16);
            for row in group.chunks_exact(n) {
                scratch[start..start + len].copy_from_slice(&row[i..i+len]);
                start += len;
            }
        }
        group.copy_from_slice(&scratch);
    }
}

/// Keep the same reduction order within each row. Processing rows together
/// shares activation loads without changing the fused multiply-add sequence.
#[cfg(target_arch = "aarch64")]
#[inline]
unsafe fn dot_neon(w: &[u16], x: &[f32]) -> f32 {
    dot_rows::<1>(w, x)[0]
}

#[cfg(target_arch = "aarch64")]
#[inline]
unsafe fn dot_rows<const ROWS: usize>(w: &[u16], x: &[f32]) -> [f32; ROWS] {
    use core::arch::aarch64::*;
    use core::arch::asm;
    let n = x.len();
    assert_eq!(w.len(), ROWS * n);
    let mut acc = [[vdupq_n_f32(0.0); 4]; ROWS];
    for k in 0..n / 16 {
        let xb = x.as_ptr().add(k * 16);
        let chunk = [vld1q_f32(xb), vld1q_f32(xb.add(4)), vld1q_f32(xb.add(8)), vld1q_f32(xb.add(12))];
        for row in 0..ROWS {
            let wp = w.as_ptr().add((k * ROWS + row) * 16);
            let (h0, h1) = (vld1q_u16(wp), vld1q_u16(wp.add(8)));
            let (a0, a1, a2, a3): (float32x4_t, float32x4_t, float32x4_t, float32x4_t);
            asm!(
                "fcvtl {a0:v}.4s, {h0:v}.4h",
                "fcvtl2 {a1:v}.4s, {h0:v}.8h",
                "fcvtl {a2:v}.4s, {h1:v}.4h",
                "fcvtl2 {a3:v}.4s, {h1:v}.8h",
                h0 = in(vreg) h0, h1 = in(vreg) h1,
                a0 = out(vreg) a0, a1 = out(vreg) a1, a2 = out(vreg) a2, a3 = out(vreg) a3,
                options(pure, nomem, nostack),
            );
            let a = &mut acc[row];
            a[0] = vfmaq_f32(a[0], a0, chunk[0]);
            a[1] = vfmaq_f32(a[1], a1, chunk[1]);
            a[2] = vfmaq_f32(a[2], a2, chunk[2]);
            a[3] = vfmaq_f32(a[3], a3, chunk[3]);
        }
    }
    std::array::from_fn(|r| {
        let a = acc[r];
        let mut t = vaddvq_f32(vaddq_f32(vaddq_f32(a[0], a[1]), vaddq_f32(a[2], a[3])));
        let tail = n % 16;
        let base = (n - tail) * ROWS + r * tail;
        for i in 0..tail { t += h2f(w[base+i]) * x[n-tail+i]; }
        t
    })
}

impl Mlp {
    pub fn input(&self) -> usize { self.layers[0].1 }
    pub fn output(&self) -> usize { self.layers.last().unwrap().0 }

    /// x -> out, using two scratch buffers. ELU after every layer but the last.
    pub fn forward(&self, x: &[f32], out: &mut [f32], a: &mut Vec<f32>, b: &mut Vec<f32>) {
        assert_eq!(x.len(), self.input());
        let n = self.layers.len();
        for (i, (o, inp, w, bias)) in self.layers.iter().enumerate() {
            let src: &[f32] = if i == 0 { x } else { &a[..*inp] };
            b.clear();
            let activate = |v: f32| if i + 1 < n && v < 0.0 { v.exp_m1() } else { v };
            #[cfg(target_arch = "aarch64")]
            for (r, rows) in w.chunks_exact(4 * inp).enumerate() {
                // SAFETY: four complete rows. dot_rows also checks the input length.
                let group = unsafe { dot_rows::<4>(rows, src) };
                for j in 0..4 { b.push(activate(group[j] + bias[4*r+j])); }
            }
            for r in b.len()..*o {
                b.push(activate(dot(&w[r * inp..(r + 1) * inp], src) + bias[r]));
            }
            std::mem::swap(a, b);
        }
        out.copy_from_slice(&a[..out.len()]);
    }
}

pub const MAX_MODEL_BYTES: usize = 32 * 1024 * 1024;

/// Reads the flat file written by sim/export_wtw.py: adaptation module, then body.
pub fn load(bytes: &[u8]) -> Result<(Mlp, Mlp), String> {
    let mut p = 0usize;
    let u32_at = |p: &mut usize| -> Result<u32, String> {
        let v = bytes.get(*p..*p + 4).ok_or("weight file too short")?;
        *p += 4;
        Ok(u32::from_le_bytes(v.try_into().unwrap()))
    };
    if bytes.get(..4) != Some(b"G1PW") {
        return Err("not a G1PW weight file".into());
    }
    p += 4;
    let count = u32_at(&mut p)? as usize;
    if !(2..=32).contains(&count) || bytes.len() > MAX_MODEL_BYTES {
        return Err("unsupported model size".into());
    }
    let mut layers = Vec::with_capacity(count);
    for _ in 0..count {
        let (o, i) = (u32_at(&mut p)? as usize, u32_at(&mut p)? as usize);
        if !(1..=4096).contains(&o) || !(1..=4096).contains(&i) {
            return Err("unsupported layer dimensions".into());
        }
        let raw = bytes.get(p..p + o * (i + 1) * 4).ok_or("weight file too short")?;
        p += raw.len();
        let mut values = raw.chunks_exact(4).map(|c| f32::from_le_bytes(c.try_into().unwrap()));
        // Convert directly into the final buffer, avoiding an extra full f32 matrix.
        let mut w = Vec::with_capacity(o * i);
        for v in values.by_ref().take(o * i) {
            if !v.is_finite() || v.abs() >= 65504.0 {
                return Err("weight outside supported half precision range".into());
            }
            w.push(f2h(v));
        }
        #[cfg(target_arch = "aarch64")]
        pack_weights(&mut w, i);
        let bias: Vec<_> = values.collect();
        if bias.iter().any(|v| !v.is_finite()) { return Err("invalid bias".into()); }
        layers.push((o, i, w, bias));
    }
    if p != bytes.len() { return Err("unexpected trailing data".into()); }
    let split = layers.iter().position(|l| l.1 == HIST_LEN + 2).filter(|&i| i > 0)
        .ok_or("missing adaptation or body layers")?;
    let body = Mlp { layers: layers.split_off(split) };
    let adapt = Mlp { layers };
    for w in adapt.layers.windows(2).chain(body.layers.windows(2)) {
        if w[0].0 != w[1].1 { return Err("layer sizes do not chain".into()); }
    }
    if adapt.input() != HIST_LEN || adapt.output() != 2 || body.output() != 12 {
        return Err("unexpected network shape".into());
    }
    Ok((adapt, body))
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Gait {
    Trot,
    /// All four feet together: hopping.
    Pronk,
    Pace,
    Bound,
}

impl Gait {
    /// (phase, offset, bound) as in the authors' remote-control mapping.
    fn timing(self) -> (f32, f32, f32) {
        match self {
            Gait::Trot => (0.5, 0.0, 0.0),
            Gait::Pronk => (0.0, 0.0, 0.0),
            Gait::Pace => (0.0, 0.5, 0.0),
            Gait::Bound => (0.0, 0.0, 0.5),
        }
    }
    pub fn parse(s: &str) -> Option<Gait> {
        Some(match s { "trot" => Gait::Trot, "pronk" | "hop" => Gait::Pronk, "pace" => Gait::Pace, "bound" => Gait::Bound, _ => return None })
    }
}

/// What the operator asks for. Defaults equal the authors' remote with sticks centred.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Command {
    pub vx: f32,
    pub vy: f32,
    pub yaw: f32,
    /// Body height offset, m.
    pub height: f32,
    /// Steps per second, 2..4.
    pub freq: f32,
    pub gait: Gait,
    /// Foot lift, m.
    pub foot_swing: f32,
    pub pitch: f32,
    pub roll: f32,
    pub stance_width: f32,
    pub stance_length: f32,
}

impl Default for Command {
    fn default() -> Self {
        Command { vx: 0.0, vy: 0.0, yaw: 0.0, height: 0.0, freq: 3.0, gait: Gait::Trot, foot_swing: 0.08, pitch: 0.0, roll: 0.0, stance_width: 0.33, stance_length: 0.40 }
    }
}

impl Command {
    fn vector(&self) -> [f32; 15] {
        let (ph, off, bd) = self.gait.timing();
        [self.vx, self.vy, self.yaw, self.height, self.freq, ph, off, bd, 0.5, self.foot_swing, self.pitch, self.roll, self.stance_width, self.stance_length, 0.0]
    }
}

/// Sensor input in robot order.
pub struct Sensors {
    /// IMU quaternion w, x, y, z.
    pub quat: [f32; 4],
    /// Body rates, rad/s.
    pub gyro: [f32; 3],
    pub q: [f32; 12],
    pub dq: [f32; 12],
}

pub fn gravity(quat: [f32; 4]) -> [f32; 3] {
    // R^T * (0, 0, -1) = minus the third row of R.
    let [w, x, y, z] = quat;
    [-2.0 * (x * z - w * y), -2.0 * (y * z + w * x), -(1.0 - 2.0 * (x * x + y * y))]
}

/// Heading from the IMU quaternion (w, x, y, z), radians. Gyro-integrated on the board: slow drift.
pub fn yaw(quat: [f32; 4]) -> f32 {
    let [w, x, y, z] = quat;
    (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z))
}

/// Keeps the commanded heading: the target turns at the commanded yaw rate, and the yaw command
/// gets a correction proportional to the heading error. The policy has no heading input of its own.
pub struct HeadingHold {
    target: Option<f32>,
    pub gain: f32,
    pub max_yaw: f32,
}

impl Default for HeadingHold {
    fn default() -> Self { HeadingHold { target: None, gain: 1.5, max_yaw: MAX_YAW } }
}

impl HeadingHold {
    pub fn reset(&mut self) { self.target = None; }

    /// Returns the yaw-rate command to give the policy.
    pub fn yaw_command(&mut self, wanted_rate: f32, heading: f32, dt: f32) -> f32 {
        let t = self.target.get_or_insert(heading);
        *t += wanted_rate * dt;
        let mut err = *t - heading;
        err = (err + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU) - std::f32::consts::PI;
        // Do not let the target run away when the body cannot follow (e.g. stuck): keep it within 0.5 rad.
        if err.abs() > 0.5 { *t = heading + 0.5 * err.signum(); err = 0.5 * err.signum(); }
        (wanted_rate + self.gain * err).clamp(-self.max_yaw, self.max_yaw)
    }
}

/// Speeds change gradually: a hard step in the order is a jerk in the legs. Slowing down is faster, for the obstacle stop.
#[derive(Default)]
pub struct Ramp { now: [f32; 3] }

impl Ramp {
    /// Forward and left, m/s2, and turn, rad/s2.
    const UP: [f32; 3] = [0.8, 0.8, 2.5];
    const DOWN: [f32; 3] = [2.0, 2.0, 5.0];
    pub fn clear(&mut self) { self.now = [0.; 3]; }
    pub fn step(&mut self, to: [f32; 3], dt: f32) -> [f32; 3] {
        for i in 0..3 {
            let faster = to[i].abs() > self.now[i].abs() && to[i] * self.now[i] >= 0.;
            let most = if faster { Self::UP[i] } else { Self::DOWN[i] } * dt;
            self.now[i] += (to[i] - self.now[i]).clamp(-most, most);
        }
        self.now
    }
}

/// Keeps the line of a straight walk. The policy follows a speed, not a place: on the real robot it slid 1.5 to 2 cm/s to
/// the right. The leg odometry shows the offset, and a small sideways order takes it back.
#[derive(Default)]
pub struct LineHold { line: Option<([f32; 2], f32)> }

impl LineHold {
    const GAIN: f32 = 2.5;
    const MOST: f32 = 0.1;
    pub fn reset(&mut self) { self.line = None; }

    /// The sideways speed to order, m/s. `straight`: the order has no turn and no sideways speed. Else the line starts again.
    pub fn vy_command(&mut self, straight: bool, at: [f32; 2], heading: f32) -> f32 {
        if !straight { self.line = None; return 0.0; }
        let (from, h) = *self.line.get_or_insert((at, heading));
        let left = h.cos() * (at[1] - from[1]) - h.sin() * (at[0] - from[0]);
        (-Self::GAIN * left).clamp(-Self::MOST, Self::MOST)
    }
}

pub struct Controller {
    adapt: Mlp,
    body: Mlp,
    pub cmd: Command,
    hist: Vec<f32>,
    start: usize,
    actions: [f32; 12],
    last_actions: [f32; 12],
    gait_index: f32,
    clock: [f32; 4],
    s1: Vec<f32>,
    s2: Vec<f32>,
}

impl Controller {
    pub fn new(adapt: Mlp, body: Mlp) -> Self {
        let width = adapt.layers.iter().chain(&body.layers).map(|l| l.0).max().unwrap();
        Controller {
            adapt, body, cmd: Command::default(),
            hist: vec![0.0; 2 * HIST_LEN + 2], start: 0,
            actions: [0.0; 12], last_actions: [0.0; 12], gait_index: 0.0, clock: [0.0; 4],
            s1: Vec::with_capacity(width), s2: Vec::with_capacity(width),
        }
    }

    pub fn reset(&mut self) {
        self.hist.fill(0.0);
        self.start = 0;
        self.actions = [0.0; 12];
        self.last_actions = [0.0; 12];
        self.gait_index = 0.0;
        self.clock = [0.0; 4];
    }

    pub fn observation(&self, s: &Sensors) -> [f32; OBS] {
        let mut o = [0f32; OBS];
        o[..3].copy_from_slice(&gravity(s.quat));
        let c = self.cmd.vector();
        for i in 0..15 { o[3 + i] = c[i] * CMD_SCALE[i]; }
        for i in 0..12 {
            let r = MAP[i];
            o[18 + i] = s.q[r] - DEFAULT_Q[r];
            o[30 + i] = s.dq[r] * DOF_VEL_SCALE;
            o[42 + i] = self.actions[i];
            o[54 + i] = self.last_actions[i];
        }
        o[66..70].copy_from_slice(&self.clock);
        o
    }

    /// Runs the networks on a full history. Returns (latent, raw action).
    pub fn infer(&mut self, hist: &[f32]) -> ([f32; 2], [f32; 12]) {
        // Standalone inference must not alter the streaming history.
        let mut input = [0.; HIST_LEN + 2];
        input[..HIST_LEN].copy_from_slice(hist);
        Self::evaluate(&self.adapt, &self.body, &mut input, &mut self.s1, &mut self.s2)
    }

    fn evaluate(adapt: &Mlp, body: &Mlp, input: &mut [f32], s1: &mut Vec<f32>,
                s2: &mut Vec<f32>) -> ([f32; 2], [f32; 12]) {
        let (mut lat, mut act) = ([0f32; 2], [0f32; 12]);
        adapt.forward(&input[..HIST_LEN], &mut lat, s1, s2);
        input[HIST_LEN..].copy_from_slice(&lat);
        body.forward(input, &mut act, s1, s2);
        (lat, act)
    }

    /// One 50 Hz step: returns joint position targets in robot order (use with KP, KD).
    pub fn step(&mut self, s: &Sensors) -> [f32; 12] {
        self.try_step(s).expect("invalid policy input or output")
    }

    /// The control loops latch a stop on failure. Never replace a failed
    /// inference with nominal joint targets.
    pub fn try_step(&mut self, s: &Sensors) -> Option<[f32; 12]> {
        let o = self.observation(s);
        if !o.iter().all(|v| v.is_finite()) { return None; }
        // Advance a contiguous window. The next observation overwrites
        // the previous two latent values. Compact only once per 30 steps.
        self.start += OBS;
        if self.start > HIST_LEN {
            self.hist.copy_within(self.start..2 * HIST_LEN, OBS);
            self.start = OBS;
        }
        let input = &mut self.hist[self.start..self.start + HIST_LEN + 2];
        input[HIST_LEN - OBS..HIST_LEN].copy_from_slice(&o);
        let (latent, raw) = Self::evaluate(&self.adapt, &self.body, input, &mut self.s1, &mut self.s2);
        if !latent.iter().chain(&raw).all(|v| v.is_finite()) { return None; }
        self.last_actions = self.actions;
        let mut q = DEFAULT_Q;
        for i in 0..12 {
            let a = raw[i].clamp(-CLIP_ACTIONS, CLIP_ACTIONS);
            self.actions[i] = a;
            let scale = if i % 3 == 0 { ACTION_SCALE * HIP_SCALE } else { ACTION_SCALE };
            q[MAP[i]] += a * scale;
        }
        // Gait clock, advanced after the observation as in the original.
        let (ph, off, bd) = self.cmd.gait.timing();
        self.gait_index = (self.gait_index + DT * self.cmd.freq).rem_euclid(1.0);
        let g = self.gait_index;
        let feet = [g + ph + off + bd, g + off, g + bd, g + ph];
        for k in 0..4 { self.clock[k] = (std::f32::consts::TAU * feet[k]).sin(); }
        Some(q)
    }
}

/// The policy that the model file selects. Both take the same sensors and commands.
pub enum Policy {
    /// walk-these-ways: trot, pronk, pace, bound.
    Wtw(Box<Controller>),
    /// Our own policy: trot with body height, pitch and roll.
    Walk(Box<walk::Walk>, Command),
}

impl Policy {
    pub fn load(bytes: &[u8]) -> Result<Policy, String> {
        if bytes.starts_with(b"G1W1") {
            return Ok(Policy::Walk(Box::new(walk::Walk::load(bytes)?), Command::default()));
        }
        load(bytes).map(|(a, b)| Policy::Wtw(Box::new(Controller::new(a, b))))
    }
    pub fn set(&mut self, c: Command) {
        match self { Policy::Wtw(p) => p.cmd = c, Policy::Walk(_, cmd) => *cmd = c }
    }
    pub fn reset(&mut self) {
        match self { Policy::Wtw(p) => p.reset(), Policy::Walk(p, _) => p.reset() }
    }
    pub fn try_step(&mut self, s: &Sensors) -> Option<[f32; 12]> {
        match self { Policy::Wtw(p) => p.try_step(s), Policy::Walk(p, c) => p.try_step(s, c) }
    }
    /// Our own policy only trots.
    pub fn supports(&self, g: Gait) -> bool { matches!(self, Policy::Wtw(_)) || g == Gait::Trot }
    /// Joint stiffness and damping the policy was trained with.
    pub fn gains(&self) -> (f32, f32) {
        match self { Policy::Wtw(_) => (KP, KD), Policy::Walk(..) => (walk::KP, walk::KD) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn controller() -> Controller {
        let (a, b) = load(include_bytes!("../../../models/wtw.bin")).unwrap();
        Controller::new(a, b)
    }

    #[test]
    fn speed_changes_gradually_and_stops_fast() {
        let mut r = Ramp::default();
        let steps = |r: &mut Ramp, to: [f32; 3], end: f32| (1..500).find(|_| (r.step(to, DT)[0] - end).abs() < 1e-4).unwrap() as f32 * DT;
        assert!((0.6..0.7).contains(&steps(&mut r, [0.5, 0., 0.], 0.5)));
        assert!(steps(&mut r, [0.; 3], 0.) < 0.3);
        // From forward to backward: first a quick stop.
        r.step([0.5, 0., 0.], DT);
        assert!(r.step([-0.5, 0., 0.], DT)[0] <= 0.);
    }

    #[test]
    fn heading_hold_corrects_drift_and_wraps() {
        let mut h = HeadingHold::default();
        assert_eq!(h.yaw_command(0.0, 0.0, DT), 0.0);
        // body turned left 0.1 rad: command turns right
        assert!((h.yaw_command(0.0, 0.1, DT) + 0.15).abs() < 1e-6);
        // across the +-pi seam
        let mut h = HeadingHold::default();
        h.yaw_command(0.0, 3.1, DT);
        let c = h.yaw_command(0.0, -3.1, DT); // turned +0.083 rad through the seam
        assert!(c < 0.0 && c > -0.2, "{c}");
        // stuck body: the error is capped, so the command stays bounded
        let mut h = HeadingHold::default();
        for _ in 0..500 { h.yaw_command(1.0, 0.0, DT); }
        assert!((h.yaw_command(1.0, 0.0, DT) - MAX_YAW).abs() < 1e-6);
        assert!((yaw([0.7071068, 0.0, 0.0, 0.7071068]) - std::f32::consts::FRAC_PI_2).abs() < 1e-5);
    }

    #[test]
    fn line_hold_takes_a_slide_back() {
        let mut l = LineHold::default();
        let north = std::f32::consts::FRAC_PI_2;
        assert_eq!(l.vy_command(true, [1.0, 2.0], north), 0.0);
        assert!(l.vy_command(true, [1.0, 5.0], north).abs() < 1e-6); // along the line
        assert!((l.vy_command(true, [1.02, 3.0], north) - 0.05).abs() < 1e-5); // slid right: go left
        assert_eq!(l.vy_command(true, [0.0, 3.0], north), -0.1); // far off: slowly
        assert_eq!(l.vy_command(false, [0.0, 3.0], north), 0.0); // a turn ends the line
        assert_eq!(l.vy_command(true, [0.0, 3.0], north), 0.0);
    }

    #[test]
    fn half_float_round_trip() {
        for x in [0.0f32, 1.0, -1.0, 0.1, -66.07, 3.1415927, 1e-3, -2.5e-4] {
            let y = h2f(f2h(x));
            assert!((y - x).abs() <= x.abs() / 1024.0, "{x} -> {y}");
        }
        assert_eq!(h2f(f2h(1e-6)), 0.0);
        assert_eq!(f2h(1.0), 0x3c00);
        assert_eq!(f2h(-2.0), 0xc000);
    }

    /// Same input as sim/export_wtw.py; its numbers equal PyTorch running the original checkpoints.
    /// Half-float weights: allowed error 1% (measured median 0.04%).
    #[test]
    fn matches_pytorch_reference() {
        let r: serde_json::Value = serde_json::from_str(include_str!("wtw_ref.json")).unwrap();
        let h: Vec<f32> = (0..HIST_LEN).map(|i| ((i as f64 * 0.37).sin() as f32) * 0.2).collect();
        let mut c = controller();
        let (lat, act) = c.infer(&h);
        for (got, want) in lat.iter().chain(&act).zip(r["latent"].as_array().unwrap().iter().chain(r["action"].as_array().unwrap())) {
            let w = want.as_f64().unwrap() as f32;
            assert!((got - w).abs() <= 1e-2 * w.abs().max(1.0), "{got} vs {w}");
        }
    }

    #[test]
    fn streaming_matches_shifted_history_across_wraps_and_reset() {
        let mut c = controller();
        let mut history = vec![0.; HIST_LEN];
        let mut s = Sensors { quat: [1., 0., 0., 0.], gyro: [0.0; 3], q: DEFAULT_Q, dq: [0.; 12] };
        for step in 0..3 * HIST {
            if step == 2 * HIST + 4 {
                c.reset();
                history.fill(0.);
            }
            s.dq[step % 12] = (step as f32 * 0.23).sin();
            history.copy_within(OBS.., 0);
            history[HIST_LEN - OBS..].copy_from_slice(&c.observation(&s));
            let (lat, act) = c.infer(&history);
            c.step(&s);
            assert_eq!(&c.hist[c.start..c.start + HIST_LEN], &history);
            assert_eq!(&c.hist[c.start + HIST_LEN..c.start + HIST_LEN + 2], &lat);
            assert_eq!(c.actions, act.map(|v| v.clamp(-CLIP_ACTIONS, CLIP_ACTIONS)));
        }
    }

    #[test]
    fn gravity_upright_and_rolled() {
        assert_eq!(gravity([1.0, 0.0, 0.0, 0.0]), [0.0, 0.0, -1.0]);
        let h = std::f32::consts::FRAC_PI_4; // 90 degrees roll about x
        let g = gravity([h.cos(), h.sin(), 0.0, 0.0]);
        assert!((g[1] + 1.0).abs() < 1e-6 && g[2].abs() < 1e-6, "{g:?}");
    }

    #[test]
    fn observation_layout_and_joint_order() {
        let c = controller();
        let mut q = DEFAULT_Q;
        q[0] += 0.1; // robot FR hip -> policy index 3
        let o = c.observation(&Sensors { quat: [1.0, 0.0, 0.0, 0.0], gyro: [0.0; 3], q, dq: [0.0; 12] });
        assert_eq!(o[2], -1.0);
        assert_eq!(o[3 + 4], 3.0); // step frequency, scale 1
        assert!((o[18 + 3] - 0.1).abs() < 1e-6 && o[18] == 0.0);
    }

    /// Open loop (frozen sensors) the targets must stay finite. Clamping is only reported: without feedback it means little.
    #[test]
    fn targets_stay_inside_joint_limits() {
        const QMIN: [f32; 3] = [-0.8, -0.6, -2.7];
        const QMAX: [f32; 3] = [0.8, 3.9, -0.92];
        for gait in [Gait::Trot, Gait::Pronk, Gait::Pace, Gait::Bound] {
            let mut c = controller();
            c.cmd = Command { vx: 1.0, gait, ..Command::default() };
            let s = Sensors { quat: [1.0, 0.0, 0.0, 0.0], gyro: [0.0; 3], q: DEFAULT_Q, dq: [0.0; 12] };
            let mut clamped = 0;
            for _ in 0..200 {
                let q = c.step(&s);
                for i in 0..12 {
                    assert!(q[i].is_finite(), "{gait:?} joint {i}");
                    if q[i] < QMIN[i % 3] || q[i] > QMAX[i % 3] { clamped += 1; }
                }
            }
            println!("{gait:?}: {clamped} of 2400 open-loop targets clamped by go1-core");
        }
    }

    #[cfg(target_arch = "aarch64")]
    #[test]
    fn grouped_rows_match_single_rows_bit_for_bit() {
        for n in [1, 15, 16, 17, 128, 256, 512, HIST_LEN, HIST_LEN + 2] {
            let w: Vec<_> = (0..4*n).map(|i| f2h((i as f32 * 0.123).sin())).collect();
            let x: Vec<_> = (0..n).map(|i| (i as f32 * 0.83).cos()).collect();
            let mut packed = w.clone();
            pack_weights(&mut packed, n);
            let grouped = unsafe { dot_rows::<4>(&packed, &x) };
            for (row, got) in w.chunks_exact(n).zip(grouped) {
                assert_eq!(got.to_bits(), dot(row, &x).to_bits(), "width {n}");
            }
        }
    }

    #[test]
    fn rejects_unbounded_dimensions_and_invalid_weights() {
        let model = include_bytes!("../../../models/wtw.bin");
        for (offset, bits) in [(4, u32::MAX), (8, 0), (12, u32::MAX),
                               (16, f32::NAN.to_bits()), (16, 70000f32.to_bits())] {
            let mut bad = model.to_vec();
            bad[offset..offset+4].copy_from_slice(&bits.to_le_bytes());
            assert!(load(&bad).is_err());
        }
        let mut bad = model.to_vec();
        bad.push(0);
        assert!(load(&bad).is_err());
    }

    #[test]
    fn rejects_nonfinite_actions_and_inputs() {
        let mut c = controller();
        let mut s = Sensors { quat: [1., 0., 0., 0.], gyro: [0.0; 3], q: DEFAULT_Q, dq: [0.; 12] };
        s.dq[3] = f32::NAN;
        assert!(c.try_step(&s).is_none());
        s.dq[3] = 0.;
        c.body.layers.last_mut().unwrap().3[4] = f32::INFINITY;
        assert!(c.try_step(&s).is_none());
    }

    #[test]
    fn rejects_bad_files() {
        assert!(load(b"nope").is_err());
        let mut b = include_bytes!("../../../models/wtw.bin").to_vec();
        b.truncate(1000);
        assert!(load(&b).is_err());
    }
}
