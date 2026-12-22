//! Our own walking policy, trained with `sim/train_walk.py`. One small network, 5 frames of history.
//! The observation must equal `Env::observe` in `sim/fast/src/lib.rs`; `walk_ref.json` tests it.

use crate::{gravity, Command, Sensors, DEFAULT_Q, DT};

const FRAME: usize = 50;
const HIST: usize = 5;
pub const INPUT: usize = FRAME * HIST;
pub const KP: f32 = 25.0;
pub const KD: f32 = 0.6;
const SCALE: [f32; 3] = [0.15, 0.3, 0.3];
const GAIT_HZ: f32 = 2.5;
const CMD_SCALE: [f32; 6] = [1.0, 1.0, 1.0, 5.0, 2.0, 2.0];

struct Layer { i: usize, w: Vec<f32>, b: Vec<f32> }

pub struct Walk {
    layers: Vec<Layer>,
    hist: [f32; INPUT],
    fresh: bool,
    action: [f32; 12],
    phase: f32,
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
        Ok(Walk { layers, hist: [0.0; INPUT], fresh: true, action: [0.0; 12], phase: 0.0, a: Vec::with_capacity(widest), b: Vec::with_capacity(widest) })
    }

    pub fn reset(&mut self) {
        (self.fresh, self.action, self.phase) = (true, [0.0; 12], 0.0);
    }

    fn frame(&self, s: &Sensors, c: &Command) -> [f32; FRAME] {
        let mut o = [0f32; FRAME];
        for i in 0..3 { o[i] = s.gyro[i] * 0.25; }
        o[3..6].copy_from_slice(&gravity(s.quat));
        for (i, v) in [c.vx, c.vy, c.yaw, c.height, c.pitch, c.roll].into_iter().enumerate() { o[6 + i] = v * CMD_SCALE[i]; }
        for i in 0..12 {
            o[12 + i] = s.q[i] - DEFAULT_Q[i];
            o[24 + i] = s.dq[i] * 0.05;
            o[36 + i] = self.action[i];
        }
        if moving(c) {
            let a = self.phase * std::f32::consts::TAU;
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
        if moving(c) { self.phase = (self.phase + GAIT_HZ * DT) % 1.0; }
        Some(std::array::from_fn(|i| DEFAULT_Q[i] + SCALE[i % 3] * self.action[i]))
    }
}

fn moving(c: &Command) -> bool { c.vx != 0.0 || c.vy != 0.0 || c.yaw != 0.0 }

#[cfg(test)]
mod tests {
    use super::*;

    fn file(weights: &[f32]) -> Vec<u8> {
        let mut b = b"G1W1".to_vec();
        for v in [1u32, 12, INPUT as u32] { b.extend(v.to_le_bytes()); }
        for v in weights { b.extend(v.to_le_bytes()); }
        b
    }

    /// The released model gives the numbers that PyTorch gives (written by sim/export_walk.py).
    #[test]
    fn equals_pytorch() {
        let mut w = Walk::load(include_bytes!("../../../models/walk.bin")).unwrap();
        let x: [f32; INPUT] = std::array::from_fn(|i| ((i as f64 * 0.37).sin() * 0.4) as f32);
        let want: Vec<f32> = include_str!("walk_ref.txt").split_whitespace().map(|v| v.parse().unwrap()).collect();
        for (a, b) in w.infer(&x).iter().zip(&want) { assert!((a - b).abs() < 2e-3, "{a} {b}"); }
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
