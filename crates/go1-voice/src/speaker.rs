//! Who is speaking: the owner or somebody else. Runs on the robot; a voice never leaves it for this.
//!
//! A network (WeSpeaker CAM++) turns 1 to 3 s of speech into a direction in 512 dimensions. The same person gives nearly the
//! same direction. Only the owner's direction is stored, in `owner.voice`, and only after `learn_voice`. Of other people
//! nothing is kept. This is a help for conversation, not a lock: a recording of the owner can fool it.

use crate::wake::{Fail, Models};
use ort::session::Session;
use ort::value::Tensor;
use std::path::PathBuf;
use std::sync::mpsc::{Receiver, Sender};

const RATE: usize = 16000;
const FFT: usize = 512;
const FRAME: usize = 400;
const STEP: usize = 160;
const MELS: usize = 80;
const SIZE: usize = 512;
/// 200 frames.
const BLOCK: usize = 199 * STEP + FRAME;
/// Likeness from which on it is the owner, and below which it is not. Between them: not sure.
const OWNER: f32 = 0.55;
const OTHER: f32 = 0.35;
/// Speech needed to learn a voice.
pub const LEARN_S: usize = 20;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Who { Owner, Other, Unsure }

pub enum Job { Judge(Vec<f32>), Learn(Vec<f32>) }
pub enum Found { Voice(Who, f32), Learned(bool) }

/// Power spectrum of one frame, 257 values. Plain radix-2 transform.
fn power(x: &[f32]) -> Vec<f32> {
    let (mut re, mut im) = (vec![0f32; FFT], vec![0f32; FFT]);
    for (i, v) in x.iter().enumerate() { re[i.reverse_bits() >> (usize::BITS - 9)] = *v; }
    let mut n = 2;
    while n <= FFT {
        for k in 0..n / 2 {
            let (s, c) = (-2. * std::f32::consts::PI * k as f32 / n as f32).sin_cos();
            for a in (k..FFT).step_by(n) {
                let b = a + n / 2;
                let (r, i) = (re[b] * c - im[b] * s, re[b] * s + im[b] * c);
                (re[b], im[b], re[a], im[a]) = (re[a] - r, im[a] - i, re[a] + r, im[a] + i);
            }
        }
        n *= 2;
    }
    (0..=FFT / 2).map(|i| re[i] * re[i] + im[i] * im[i]).collect()
}

/// Log mel levels as Kaldi makes them: 80 bands, 25 ms each 10 ms, Hamming window, mean of each band taken off.
fn features(x: &[f32]) -> Vec<f32> {
    let mel = |f: f32| 1127. * (1. + f / 700.).ln();
    let (low, wide) = (mel(20.), (mel(8000.) - mel(20.)) / (MELS + 1) as f32);
    let at: Vec<f32> = (0..FFT / 2).map(|i| (mel(i as f32 * RATE as f32 / FFT as f32) - low) / wide).collect();
    let n = if x.len() < FRAME { 0 } else { 1 + (x.len() - FRAME) / STEP };
    let mut out = Vec::with_capacity(n * MELS);
    for k in 0..n {
        let f = &x[k * STEP..k * STEP + FRAME];
        let m = f.iter().sum::<f32>() / FRAME as f32;
        let y: Vec<f32> = (0..FRAME).map(|i| {
            let v = (f[i] - m) - 0.97 * (f[i.max(1) - 1] - m);
            v * 32768. * (0.54 - 0.46 * (2. * std::f32::consts::PI * i as f32 / (FRAME - 1) as f32).cos())
        }).collect();
        let p = power(&y);
        let mut e = [0f32; MELS];
        for (i, a) in at.iter().enumerate() {
            let (b, part) = (a.floor(), a - a.floor());
            if b >= 0. && (b as usize) < MELS { e[b as usize] += part * p[i]; }
            if b >= 1. && (b as usize) <= MELS { e[b as usize - 1] += (1. - part) * p[i]; }
        }
        out.extend(e.iter().map(|v| v.max(1.19e-7).ln()));
    }
    for b in 0..MELS {
        let m = (0..n).map(|k| out[k * MELS + b]).sum::<f32>() / n.max(1) as f32;
        for k in 0..n { out[k * MELS + b] -= m; }
    }
    out
}

/// Blocks each second and one at the very end.
fn starts(n: usize) -> Vec<usize> {
    let last = n - BLOCK;
    (0..last).step_by(RATE).filter(|a| last - a > RATE / 4).chain([last]).collect()
}

fn unit(mut v: Vec<f32>) -> Vec<f32> {
    let n = v.iter().map(|v| v * v).sum::<f32>().sqrt().max(1e-9);
    v.iter_mut().for_each(|v| *v /= n);
    v
}
fn like(a: &[f32], b: &[f32]) -> f32 { a.iter().zip(b).map(|(a, b)| a * b).sum() }
fn judge(score: f32) -> Who { if score >= OWNER { Who::Owner } else if score < OTHER { Who::Other } else { Who::Unsure } }

/// The common direction of several pieces, if they are one voice: most pieces must be like most of the others.
fn common(pieces: &[Vec<f32>]) -> Option<Vec<f32>> {
    let fits = |p: &&Vec<f32>| pieces.iter().filter(|q| like(p, q) > OTHER).count() * 4 >= pieces.len() * 3;
    let good: Vec<_> = pieces.iter().filter(fits).collect();
    (pieces.len() >= 4 && good.len() * 4 >= pieces.len() * 3).then(|| unit((0..SIZE).map(|i| good.iter().map(|p| p[i]).sum()).collect()))
}

pub struct Speaker { net: Session, file: PathBuf, owner: Option<Vec<f32>> }

impl Speaker {
    pub fn open(models: &Models, dir: &std::path::Path) -> Result<Speaker, Fail> {
        let file = dir.join("owner.voice");
        let owner = std::fs::read(&file).ok().map(|b| b.chunks_exact(4).map(|b| f32::from_le_bytes(b.try_into().unwrap())).collect::<Vec<_>>())
            .filter(|v| v.len() == SIZE && v.iter().all(|v| v.is_finite())).map(unit);
        Ok(Speaker { net: models.load("speaker.onnx")?, file, owner })
    }
    pub fn knows(&self) -> bool { self.owner.is_some() }

    /// Always whole blocks of 2 s: with a short rest at the end ONNX Runtime 1.28 on ARM gives wrong results for this network.
    /// Shorter speech is repeated, longer speech is the mean of blocks that overlap.
    pub fn voice(&mut self, x: &[f32]) -> Result<Vec<f32>, Fail> {
        let x: Vec<f32> = x.iter().copied().cycle().take(x.len().max(BLOCK)).collect();
        let mut sum = vec![0f32; SIZE];
        for at in starts(x.len()) {
            let out = self.net.run(ort::inputs![Tensor::from_array(([1usize, 200, MELS], features(&x[at..at + BLOCK])))?])?;
            sum.iter_mut().zip(unit(out[0].try_extract_tensor::<f32>()?.1.to_vec())).for_each(|(s, v)| *s += v);
        }
        Ok(unit(sum))
    }

    fn learn(&mut self, x: &[f32]) -> Result<bool, Fail> {
        let pieces = x.chunks_exact(BLOCK).map(|p| self.voice(p)).collect::<Result<Vec<_>, _>>()?;
        let Some(v) = common(&pieces) else { return Ok(false) };
        let new = self.file.with_extension("new");
        std::fs::write(&new, v.iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>())?;
        std::fs::rename(&new, &self.file)?;
        self.owner = Some(v);
        Ok(true)
    }

    /// Work in an own thread: one judgement takes longer than a piece of sound.
    pub fn work(mut self) -> (Sender<Job>, Receiver<Found>) {
        let ((jobs, todo), (done, found)) = (std::sync::mpsc::channel::<Job>(), std::sync::mpsc::channel());
        std::thread::spawn(move || for j in todo {
            let r = match j {
                Job::Judge(x) => { let Some(o) = self.owner.clone() else { continue }; self.voice(&x).map(|v| { let s = like(&v, &o); Found::Voice(judge(s), s) }) }
                Job::Learn(x) => self.learn(&x).map(Found::Learned),
            };
            match r { Ok(f) => if done.send(f).is_err() { return }, Err(e) => eprintln!("go1-voice: speaker: {e}") }
        });
        (jobs, found)
    }
}

/// Collects speech of one person and says when there is enough to judge.
#[derive(Default)]
pub struct Ear { speech: Vec<f32>, new: usize, silent: usize }

impl Ear {
    /// One piece of 20 ms. Returns up to 3 s of speech: after the first 1.5 s, then each 1.5 s, and at the end of a sentence.
    pub fn add(&mut self, x: &[f32], speech: bool) -> Option<Vec<f32>> {
        if speech { self.speech.extend_from_slice(x); self.new += x.len(); self.silent = 0; } else { self.silent += 1; }
        let ended = self.silent == 25; // 0.5 s
        if self.speech.len() > 3 * RATE { self.speech.drain(..self.speech.len() - 3 * RATE); }
        let out = (self.new >= RATE * 3 / 2 || ended && self.new >= RATE / 2 && self.speech.len() >= RATE * 3 / 2).then(|| { self.new = 0; self.speech.clone() });
        if ended { self.speech.clear(); self.new = 0; } // the next sentence may be of another person
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_tone_is_in_its_band() {
        let x: Vec<f32> = (0..RATE).map(|i| (2. * std::f32::consts::PI * 1000. * i as f32 / RATE as f32).sin() * if i < RATE / 2 { 0.01 } else { 0.5 }).collect();
        let f = features(&x);
        assert_eq!(f.len(), 98 * MELS);
        // 1000 Hz is 1000 mel: band (1000 - 31.7) / 34.7 - 1 = 27. Its level rises in the second half, the mean of a band is 0.
        let last = &f[97 * MELS..];
        assert!(last[27] > 3., "{:?}", &last[24..30]);
        assert!((0..MELS).all(|b| (0..98).map(|k| f[k * MELS + b]).sum::<f32>().abs() < 0.05));
        let p = power(&x[..FRAME]);
        let top = (0..257).max_by(|a, b| p[*a].total_cmp(&p[*b])).unwrap();
        assert_eq!(top, 32);
    }

    #[test]
    fn whole_blocks_only() {
        assert_eq!(features(&vec![0.; BLOCK]).len(), 200 * MELS);
        assert_eq!((starts(BLOCK), starts(3 * RATE)), (vec![0], vec![0, 3 * RATE - BLOCK]));
    }

    #[test]
    fn learns_one_voice_only() {
        let v = |k: usize, tilt: f32| { let mut v = vec![0f32; SIZE]; v[k] = 1.; v[k + 1] = tilt; unit(v) };
        let own = common(&[v(0, 0.1), v(0, -0.2), v(0, 0.3), v(0, 0.), v(0, 0.2)]).unwrap();
        assert_eq!((judge(like(&own, &v(0, 0.2))), judge(like(&own, &v(9, 0.)))), (Who::Owner, Who::Other));
        assert!(common(&[v(0, 0.), v(0, 0.), v(5, 0.), v(5, 0.), v(9, 0.), v(9, 0.)]).is_none());
        assert!(common(&[v(0, 0.), v(0, 0.), v(0, 0.), v(5, 0.), v(5, 0.), v(5, 0.)]).is_none());
        assert!(common(&vec![v(0, 0.); 3]).is_none());
    }

    #[test]
    fn judges_after_enough_speech_and_keeps_people_apart() {
        let (mut e, piece) = (Ear::default(), [0.1f32; 320]);
        let got: Vec<usize> = (0..200).filter_map(|_| e.add(&piece, true).map(|x| x.len())).collect();
        assert_eq!(got, [RATE * 3 / 2, RATE * 3]);
        let mut e = Ear::default();
        for _ in 0..70 { assert!(e.add(&piece, true).is_none()); } // 1.4 s is too short
        assert!((0..60).all(|_| e.add(&piece, false).is_none()));
        let first = (0..100).filter_map(|_| e.add(&piece, true)).count();
        assert_eq!((first, (0..30).find_map(|_| e.add(&piece, false)).unwrap().len()), (1, 100 * 320));
    }
}
