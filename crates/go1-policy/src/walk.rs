//! Our own walking and jumping policies, trained with `sim/train_walk.py`. One small network, 5 frames of history.
//! The observation must equal `Env::observe` in `sim/fast/src/lib.rs`; the `_ref.txt` files test the network.

use crate::{gravity, Command, Sensors, DEFAULT_Q, DT};

const FRAME: usize = 50;
const HIST: usize = 5;
pub const INPUT: usize = FRAME * HIST;
pub const KP: f32 = 25.0;
pub const KD: f32 = 0.6;
const SCALE: [f32; 3] = [0.15, 0.3, 0.3];
const GAIT_HZ: f32 = 2.5;
const CMD_SCALE: [f32; 6] = [1.0, 1.0, 1.0, 5.0, 2.0, 10.0];

/// One jump on the policy's clock, s. Equal to JUMP_TIME in the simulator.
pub const JUMP_TIME: f32 = 1.2;
/// Trained range of the jump command, m.
pub const JUMP_HEIGHT: (f32, f32) = (0.06, 0.30);
pub const JUMP_LENGTH: (f32, f32) = (0.0, 0.90);

/// Diagonal stand: the lifted front leg reaches forward, the lifted hind leg back. Equal to DIAG_* and REAR_TIME in the simulator.
const DIAG_FRONT: [f32; 3] = [0.0, -0.4, -1.5];
const DIAG_HIND: [f32; 3] = [0.0, 2.2, -1.1];
const REAR_TIME: f32 = 0.5;
/// Order for the body height that means: two feet up.
pub const BALANCE_UP: f32 = 0.2;

struct Layer { i: usize, w: Vec<f32>, b: Vec<f32> }

pub struct Walk {
    layers: Vec<Layer>,
    hist: [f32; INPUT],
    fresh: bool,
    action: [f32; 12],
    phase: f32,
    /// Jump policy: seconds since the jump began; negative while it waits. None: walking policy.
    jump: Option<f32>,
    /// Balance policy: how far the pose that actions are counted from has moved to the diagonal stand, 0 to 1.
    rear: Option<f32>,
    a: Vec<f32>,
    b: Vec<f32>,
}

#[inline]
fn dot(w: &[f32], x: &[f32]) -> f32 {
    // Eight running sums, so the compiler can use the vector unit.
    let mut s = [0f32; 8];
    let (cw, cx) = (w.chunks_exact(8), x.chunks_exact(8));
    let tail: f32 = cw.remainder().iter().zip(cx.remainder()).map(|(a, b)| a * b).sum();
    for (w, x) in cw.zip(cx) { for k in 0..8 { s[k] += w[k] * x[k]; } }
    s.iter().sum::<f32>() + tail
}

impl Walk {
    /// File: "G1W1", layer count, then per layer: outputs, inputs, weights by row, biases (little-endian f32).
    pub fn load(bytes: &[u8]) -> Result<Walk, String> {
        let mut words = bytes.strip_prefix(b"G1W1").ok_or("not a G1W1 weight file")?.chunks_exact(4);
        if !words.remainder().is_empty() { return Err("weight file is cut off".into()); }
        let mut next = || words.next().map(|c| <[u8; 4]>::try_from(c).unwrap()).ok_or("weight file too short");
        let count = u32::from_le_bytes(next()?);
        if !(1..=8).contains(&count) { return Err("unsupported layer count".into()); }
        let (mut layers, mut width) = (Vec::new(), INPUT);
        for _ in 0..count {
            let (o, i) = (u32::from_le_bytes(next()?) as usize, u32::from_le_bytes(next()?) as usize);
            if i != width || !(1..=1024).contains(&o) { return Err("layer sizes do not chain".into()); }
            let v = (0..o * (i + 1)).map(|_| next().map(f32::from_le_bytes)).collect::<Result<Vec<_>, _>>()?;
            if v.iter().any(|x| !x.is_finite()) { return Err("weight is not a finite number".into()); }
            layers.push(Layer { i, w: v[..o * i].to_vec(), b: v[o * i..].to_vec() });
            width = o;
        }
        if width != 12 || next().is_ok() { return Err("unexpected network shape".into()); }
        let widest = layers.iter().map(|l| l.b.len()).max().unwrap();
        Ok(Walk { layers, hist: [0.0; INPUT], fresh: true, action: [0.0; 12], phase: 0.0, jump: None, rear: None, a: Vec::with_capacity(widest), b: Vec::with_capacity(widest) })
    }

    pub fn reset(&mut self) {
        (self.fresh, self.action, self.phase) = (true, [0.0; 12], 0.0);
    }

    /// Start one jump after `wait` seconds of standing. In a jump `vx` is the length and `height` the rise, in m.
    pub fn start_jump(&mut self, wait: f32) { self.reset(); self.jump = Some(-wait); }
    /// Start the diagonal stand. In it `vy` above 0 lifts the right front and left hind foot, below 0 the others, and `height` = BALANCE_UP means up.
    pub fn start_balance(&mut self) { self.reset(); self.rear = Some(0.0); }
    pub fn jump_clock(&self) -> Option<f32> { self.jump }
    fn moving(&self, c: &Command) -> bool {
        if self.rear.is_some() { return false; }
        match self.jump { Some(t) => (0.0..JUMP_TIME).contains(&t), None => c.vx != 0.0 || c.vy != 0.0 || c.yaw != 0.0 }
    }

    fn frame(&self, s: &Sensors, c: &Command) -> [f32; FRAME] {
        let mut o = [0f32; FRAME];
        for i in 0..3 { o[i] = s.gyro[i] * 0.25; }
        o[3..6].copy_from_slice(&gravity(s.quat));
        let active = self.moving(c);
        if active || self.jump.is_none() {
            // The lift of the feet is an order of the walk only.
            let lift = if self.jump.is_none() { c.foot_swing } else { 0.0 };
            for (i, v) in [c.vx, c.vy, c.yaw, c.height, c.pitch, lift].into_iter().enumerate() { o[6 + i] = v * CMD_SCALE[i]; }
        }
        for i in 0..12 {
            o[12 + i] = s.q[i] - DEFAULT_Q[i];
            o[24 + i] = s.dq[i] * 0.05;
            o[36 + i] = self.action[i];
        }
        if active {
            let a = self.jump.map_or(self.phase, |t| t / JUMP_TIME) * std::f32::consts::TAU;
            (o[48], o[49]) = a.sin_cos();
        }
        o
    }

    /// The network alone: normalized history in, action out.
    pub fn infer(&mut self, input: &[f32; INPUT]) -> [f32; 12] {
        self.a.clear();
        self.a.extend_from_slice(input);
        for (k, l) in self.layers.iter().enumerate() {
            self.b.clear();
            for (row, bias) in l.w.chunks_exact(l.i).zip(&l.b) {
                let y = dot(row, &self.a) + bias;
                self.b.push(if k + 1 == self.layers.len() || y > 0.0 { y } else { y.exp_m1() });
            }
            std::mem::swap(&mut self.a, &mut self.b);
        }
        std::array::from_fn(|i| self.a[i])
    }

    /// One 50 Hz step. Joint targets in robot order, for KP and KD. None: bad input or output.
    pub fn try_step(&mut self, s: &Sensors, c: &Command) -> Option<[f32; 12]> {
        let o = self.frame(s, c);
        if !o.iter().all(|v| v.is_finite()) { return None; }
        self.hist.copy_within(0..INPUT - FRAME, FRAME);
        self.hist[..FRAME].copy_from_slice(&o);
        if self.fresh {
            for h in 1..HIST { self.hist.copy_within(0..FRAME, h * FRAME); }
            self.fresh = false;
        }
        let input = self.hist;
        let a = self.infer(&input);
        if !a.iter().all(|v| v.is_finite()) { return None; }
        self.action = a.map(|v| v.clamp(-6.0, 6.0));
        if let Some(t) = &mut self.jump { *t += DT; }
        else if self.moving(c) { self.phase = (self.phase + GAIT_HZ * DT) % 1.0; }
        let mut base = DEFAULT_Q;
        if let Some(rear) = &mut self.rear {
            let to = if c.height > 0.0 { 1.0 } else { 0.0 };
            *rear += (to - *rear).clamp(-DT / REAR_TIME, DT / REAR_TIME);
            for (leg, q) in if c.vy > 0.0 { [(0, DIAG_FRONT), (3, DIAG_HIND)] } else { [(1, DIAG_FRONT), (2, DIAG_HIND)] } {
                for i in 0..3 { base[leg * 3 + i] += *rear * (q[i] - base[leg * 3 + i]); }
            }
        }
        Some(std::array::from_fn(|i| base[i] + SCALE[i % 3] * self.action[i]))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn file(weights: &[f32]) -> Vec<u8> {
        let mut b = b"G1W1".to_vec();
        for v in [1u32, 12, INPUT as u32] { b.extend(v.to_le_bytes()); }
        for v in weights { b.extend(v.to_le_bytes()); }
        b
    }

    /// The released models give the numbers that PyTorch gives (written by sim/export_walk.py).
    #[test]
    fn equals_pytorch() {
        let x: [f32; INPUT] = std::array::from_fn(|i| ((i as f64 * 0.37).sin() * 0.4) as f32);
        for (model, want) in [(&include_bytes!("../../../models/walk.bin")[..], include_str!("walk_ref.txt")),
                              (&include_bytes!("../../../models/jump.bin")[..], include_str!("jump_ref.txt")),
                              (&include_bytes!("../../../models/rise.bin")[..], include_str!("rise_ref.txt")),
                              (&include_bytes!("../../../models/balance.bin")[..], include_str!("balance_ref.txt"))] {
            let want: Vec<f32> = want.split_whitespace().map(|v| v.parse().unwrap()).collect();
            assert_eq!(want.len(), 12);
            for (a, b) in Walk::load(model).unwrap().infer(&x).iter().zip(&want) { assert!((a - b).abs() < 2e-3, "{a} {b}"); }
        }
    }

    /// The jump command and clock are visible only while the jump runs, as in the simulator.
    #[test]
    fn jump_clock_runs_once() {
        let mut w = Walk::load(&file(&vec![0.0; 12 * (INPUT + 1)])).unwrap();
        let s = Sensors { quat: [1.0, 0.0, 0.0, 0.0], gyro: [0.0; 3], q: DEFAULT_Q, dq: [0.0; 12] };
        let c = Command { vx: 0.3, height: 0.1, ..Default::default() };
        w.start_jump(0.1);
        let mut on = 0;
        for i in 0..100 {
            w.try_step(&s, &c).unwrap();
            let seen = w.hist[6] != 0.0;
            assert_eq!(seen, w.hist[9] != 0.0);
            assert_eq!(seen, w.hist[48] != 0.0 || w.hist[49] != 0.0);
            if i < 4 || i > 66 { assert!(!seen, "{i}"); }
            on += seen as u32;
        }
        assert!((59..=61).contains(&on), "{on}");
    }

    /// The lifted legs move to their pose in half a second, and the network sees no gait clock.
    #[test]
    fn balance_moves_one_diagonal() {
        let mut w = Walk::load(&file(&vec![0.0; 12 * (INPUT + 1)])).unwrap();
        let s = Sensors { quat: [1.0, 0.0, 0.0, 0.0], gyro: [0.0; 3], q: DEFAULT_Q, dq: [0.0; 12] };
        w.start_balance();
        let c = Command { vy: 1.0, height: BALANCE_UP, foot_swing: 0.0, ..Default::default() };
        let mut q = DEFAULT_Q;
        for _ in 0..26 { q = w.try_step(&s, &c).unwrap(); }
        for (leg, want) in [(0, DIAG_FRONT), (3, DIAG_HIND)] { for i in 0..3 { assert!((q[leg * 3 + i] - want[i]).abs() < 1e-4); } }
        assert_eq!(q[3..9], DEFAULT_Q[3..9]);
        assert_eq!((w.hist[48], w.hist[49], w.hist[9]), (0.0, 0.0, 1.0));
        for _ in 0..26 { q = w.try_step(&s, &Command { height: 0.0, ..c }).unwrap(); }
        for (a, b) in q.iter().zip(&DEFAULT_Q) { assert!((a - b).abs() < 1e-4); }
    }

    #[test]
    fn rejects_damaged_files() {
        let good = file(&vec![0.0; 12 * (INPUT + 1)]);
        assert!(Walk::load(&good).is_ok());
        assert!(Walk::load(&good[..good.len() - 4]).is_err());
        assert!(Walk::load(&[&good[..], &[0; 4]].concat()).is_err());
        assert!(Walk::load(b"G1PW").is_err());
        let mut nan = vec![0.0; 12 * (INPUT + 1)];
        nan[7] = f32::NAN;
        assert!(Walk::load(&file(&nan)).is_err());
    }

    #[test]
    fn zero_network_holds_the_stand_pose() {
        let mut w = Walk::load(&file(&vec![0.0; 12 * (INPUT + 1)])).unwrap();
        let mut s = Sensors { quat: [1.0, 0.0, 0.0, 0.0], gyro: [0.0; 3], q: DEFAULT_Q, dq: [0.0; 12] };
        let c = Command { vx: 0.5, ..Default::default() };
        assert_eq!(w.try_step(&s, &c), Some(DEFAULT_Q));
        assert!((w.phase - GAIT_HZ * DT).abs() < 1e-6);
        // First frame fills the history; newest frame is first; gravity points down.
        assert_eq!(w.hist[..FRAME], w.hist[FRAME * 4..]);
        assert_eq!(w.hist[3..7], [0.0, 0.0, -1.0, 0.5]);
        s.dq[3] = f32::NAN;
        assert_eq!(w.try_step(&s, &c), None);
    }
}
