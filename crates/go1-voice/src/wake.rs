//! Listening on the robot itself: the phrases "Hey Hermes" and "Hermes, stop", and whether somebody speaks.
//!
//! Phrases: the speech features of openWakeWord (two ONNX models), then our own small network, trained with the noise of
//! this robot's motors and fans (tools/wake). Speech: the Silero detector. All run on one ONNX Runtime library.

use ort::session::{builder::GraphOptimizationLevel, Session};
use ort::value::Tensor;
use std::path::Path;

const MEL: usize = 32;
/// Features see 76 mel frames, a phrase 16 features: together 2 s.
const FRAMES: usize = 76;
const EMB: usize = 96;
const STEPS: usize = 16;
/// 80 ms, one step of the phrase network. The mel model needs 30 ms before it.
const HOP: usize = 1280;
const LEAD: usize = 480;
/// Step and look-back of the speech detector.
const VAD: usize = 512;
const VAD_LEAD: usize = 64;

/// What was said. Both numbers are 0 to 1.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Scores { pub wake: f32, pub stop: f32 }

/// The trained part: two layers with normalisation. File of tools/wake/train.py: f32 little endian.
struct Head { width: usize, w: Vec<f32> }

impl Head {
    fn read(bytes: &[u8]) -> Option<Head> {
        let w: Vec<f32> = bytes.chunks_exact(4).map(|b| f32::from_le_bytes(b.try_into().unwrap())).collect();
        let width = *w.first()? as usize;
        let want = 1 + 2 * EMB + (STEPS * EMB + 1) * width + 2 * width + (width + 1) * width + 2 * width + (width + 1) * 2;
        (width > 0 && w.len() == want && w.iter().all(|v| v.is_finite())).then_some(Head { width, w })
    }

    fn score(&self, x: &[f32]) -> Scores {
        let mut at = 1;
        let mut part = |n: usize| { at += n; &self.w[at - n..at] };
        let (mean, sd) = (part(EMB), part(EMB));
        let mut v: Vec<f32> = x.iter().enumerate().map(|(i, x)| (x - mean[i % EMB]) / sd[i % EMB]).collect();
        for _ in 0..2 {
            let (w, b, gain, shift) = (part(v.len() * self.width), part(self.width), part(self.width), part(self.width));
            let y: Vec<f32> = w.chunks_exact(v.len()).zip(b).map(|(w, b)| w.iter().zip(&v).map(|(a, b)| a * b).sum::<f32>() + b).collect();
            let n = y.len() as f32;
            let m = y.iter().sum::<f32>() / n;
            let s = (y.iter().map(|y| (y - m).powi(2)).sum::<f32>() / n + 1e-5).sqrt();
            v = y.iter().zip(gain.iter().zip(shift)).map(|(y, (g, b))| ((y - m) / s * g + b).max(0.)).collect();
        }
        let (w, b) = (part(2 * self.width), part(2));
        let out = |k: usize| { let z = w[k * self.width..][..self.width].iter().zip(&v).map(|(a, b)| a * b).sum::<f32>() + b[k]; 1. / (1. + (-z).exp()) };
        Scores { wake: out(0), stop: out(1) }
    }
}

pub struct Wake {
    mel: Session, emb: Session, vad: Session, head: Head,
    sound: Vec<f32>, mels: Vec<f32>, embs: Vec<f32>,
    vad_sound: Vec<f32>, vad_state: Vec<f32>, speech: f32, silent: usize, pub forget: bool,
}

pub type Fail = Box<dyn std::error::Error + Send + Sync>;

/// The directory with the ONNX library and models, see docs/agent.md.
pub struct Models { env: ort::environment::Environment, dir: std::path::PathBuf }

impl Models {
    pub fn open(dir: &Path) -> Result<Models, Fail> {
        let lib = dir.join(if cfg!(target_os = "macos") { "libonnxruntime.dylib" } else { "libonnxruntime.so" });
        Ok(Models { env: ort::init_from(&lib)?.build()?, dir: dir.into() })
    }
    pub fn load(&self, name: &str) -> Result<Session, Fail> {
        let mut b = Session::builder(&self.env).map_err(|e| e.to_string())?.with_intra_threads(1).map_err(|e| e.to_string())?.with_optimization_level(GraphOptimizationLevel::Level3).map_err(|e| e.to_string())?;
        b.commit_from_file(self.dir.join(name)).map_err(|e| format!("{name}: {e}").into())
    }
}

impl Wake {
    pub fn open(models: &Models) -> Result<Wake, Fail> {
        let load = |n: &str| models.load(n);
        let head = Head::read(include_bytes!("../../../models/wake.bin")).ok_or("models/wake.bin is damaged")?;
        let (mel, emb, vad) = (load("melspectrogram.onnx")?, load("embedding_model.onnx")?, load("silero_vad.onnx")?);
        Ok(Wake { mel, emb, vad, head, sound: vec![0.; LEAD], mels: vec![1.; FRAMES * MEL], embs: vec![], vad_sound: vec![0.; VAD_LEAD], vad_state: vec![0.; 256], speech: 0., silent: 0, forget: true })
    }

    /// Next piece of sound, 16 kHz, -1 to 1. Returns the scores each 80 ms, from 1.3 s after the start.
    pub fn hear(&mut self, x: &[f32]) -> Result<Option<Scores>, Fail> {
        self.sound.extend(x.iter().map(|v| v * 32767.));
        let mut best = None;
        while self.sound.len() >= LEAD + HOP {
            let piece = Tensor::from_array(([1usize, LEAD + HOP], self.sound[..LEAD + HOP].to_vec()))?;
            let out = self.mel.run(ort::inputs![piece])?;
            self.mels.extend(out[0].try_extract_tensor::<f32>()?.1.iter().map(|v| v / 10. + 2.));
            drop(out);
            self.sound.drain(..HOP);
            self.mels.drain(..self.mels.len() - FRAMES * MEL);
            let out = self.emb.run(ort::inputs![Tensor::from_array(([1usize, FRAMES, MEL, 1], self.mels.clone()))?])?;
            self.embs.extend_from_slice(out[0].try_extract_tensor::<f32>()?.1);
            if self.embs.len() > STEPS * EMB { self.embs.drain(..self.embs.len() - STEPS * EMB); }
            if self.embs.len() == STEPS * EMB { best = Some(self.head.score(&self.embs)); }
        }
        Ok(best)
    }

    /// Does somebody speak in this piece of sound? Changes each 32 ms.
    pub fn speech(&mut self, x: &[f32]) -> Result<f32, Fail> {
        self.vad_sound.extend_from_slice(x);
        while self.vad_sound.len() >= VAD_LEAD + VAD {
            let out = self.vad.run(ort::inputs![
                "input" => Tensor::from_array(([1usize, VAD_LEAD + VAD], self.vad_sound[..VAD_LEAD + VAD].to_vec()))?,
                "state" => Tensor::from_array(([2usize, 1, 128], self.vad_state.clone()))?,
                "sr" => Tensor::from_array(([1usize], vec![16000i64]))?])?;
            self.speech = out["output"].try_extract_tensor::<f32>()?.1[0];
            self.vad_state = out["stateN"].try_extract_tensor::<f32>()?.1.to_vec();
            drop(out);
            self.vad_sound.drain(..VAD);
            // Its memory of a long time without speech can hide the next words. So after 4 s without speech it starts fresh.
            self.silent = if self.speech > 0.4 { 0 } else { self.silent + 1 };
            if self.forget && self.silent >= 125 { self.silent = 0; self.vad_state.fill(0.); }
        }
        Ok(self.speech)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One example with the answer of the training program.
    #[test]
    fn network_answers_as_in_training() {
        let c: Vec<f32> = include_bytes!("../../../models/wake_check.bin").chunks_exact(4).map(|b| f32::from_le_bytes(b.try_into().unwrap())).collect();
        let s = Head::read(include_bytes!("../../../models/wake.bin")).unwrap().score(&c[..STEPS * EMB]);
        assert!((s.wake - c[STEPS * EMB]).abs() < 1e-3 && (s.stop - c[STEPS * EMB + 1]).abs() < 1e-3, "{s:?}");
        assert!(Head::read(&[0; 100]).is_none());
    }
}
