//! go1-voice: talk with an AI agent through the robot. Runs on the Raspberry Pi.
//!
//! microphone (go1-face) -> wake word, here -> speech to text, API -> agent, API -> text to speech, API -> speaker
//!
//! Only what is said after the wake word leaves the robot. The answer is spoken sentence by sentence while the agent
//! still writes. "Hermes stop" or "robot stop" works at any time, without a network: it ends the speech and the walk.
//! After an answer the robot listens a few seconds more, without the wake word.
//!
//! With LIVE_KEY the conversation is live instead (live.rs): a fast voice model hears and speaks at the same time and asks the
//! agent for everything real. It is connected only from the wake word to a silence of LIVE_IDLE_S. If it does not answer,
//! the slower way above takes over.
//!
//! Environment:
//!   GO1_VOICE_AUDIO  sound of go1-face, 192.168.123.13:8018     GO1_FACE  its lights, 192.168.123.13:8017
//!   GO1_VOICE_DIR    models, library, owner.voice                GO1_API   go1d, for stop, 127.0.0.1:8000
//!   SPEECH_URL       OpenAI-style API, https://api.deepinfra.com/v1/openai     SPEECH_KEY
//!   STT_MODEL  TTS_MODEL  TTS_VOICE
//!   LIVE_KEY  LIVE_MODEL  LIVE_VOICE  LIVE_URL       live conversation
//!   LIVE_LANGUAGES   what people here speak, the usual one first: en-US,uk-UA. Without it short words are taken for other languages
//!   LIVE_GAIN        louder speech, 1 = as it comes. Too loud, and the robot does not hear you interrupt
//!   LIVE_EYES        0: no camera pictures to the voice model, only the state of the body
//!   LIVE_IDLE_S      silence that ends it, 8         LIVE_MINUTES     most minutes in 24 h, 60
//!   TTS_GAIN         louder speech, 1 = as it comes
//!   GREETINGS        what the robot says when it hears only its name, one of them, separated by |
//!   AGENT_URL        OpenAI-style API of the agent, .../v1       AGENT_KEY   AGENT_MODEL

mod feel;
mod live;
mod speaker;
mod wake;

use serde_json::{json, Value};
use std::collections::VecDeque;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpStream, UdpSocket};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const RATE: usize = 16000;
/// One piece of sound, 20 ms.
const PIECE: usize = RATE / 50;
/// The microphone runs at a low fixed level, so that the own voice does not overload it. This brings a voice to the level the
/// networks were trained with.
const MIC: f32 = 10.;
fn lift(x: &[f32]) -> Vec<f32> { x.iter().map(|v| (v * MIC).clamp(-1., 1.)).collect() }

/// From this score on a phrase counts.
const STOP_AT: f32 = 0.5;

/// So much speech near a call means that a person called, not a noise. A quiet person can have less.
const VOICE_S: f32 = 0.16;

/// The name was called: one clear step of 80 ms, or a few weaker ones in a row. Computer voices give many clear steps, people
/// in the noise of the robot often only one (measured 2026-12-24). A wrong wake costs one greeting.
/// A weak call counts only with a voice in it: `voice` is the time with speech in the last 1.5 s. Noise alone gives weak calls too.
fn name_called(now: f32, last: f32, older: f32, voice: f32) -> bool { now.min(last) > 0.6 || voice >= VOICE_S && (now > 0.55 || now > 0.25 && now + last + older > 0.85) }

/// Noise in a quiet room sometimes sounds like the name. So a call counts only with a voice near it: in the 1.5 s before, or
/// in the 0.8 s after, as the voice detector is slower than the name.
#[derive(Default, Clone, Copy)]
struct Name { wait: u8 }

impl Name {
    /// Each 20 ms. `voice`: seconds of speech in the last 1.5 s.
    fn step(&mut self, called: bool, voice: f32) -> bool {
        self.wait = if called { 40 } else { self.wait.saturating_sub(1) };
        let yes = self.wait > 0 && voice >= 0.1;
        if yes { self.wait = 0; }
        yes
    }
}

/// The detectors get sound with a level, see `live::Level`. Peaks below this are noise. With 0.02 the noise of a quiet room came up
/// with the voice, and the voice detector found 0 s of speech in 6 s; with 0.07 it found 4 s (measured on the robot, 2026-12-25).
const NOISE: f32 = 0.07;

fn env(k: &str, d: &str) -> String { std::env::var(k).unwrap_or_else(|_| d.to_string()) }

/// What is said: from just before the first word to a pause.
struct Take { sound: Vec<f32>, spoken: usize, silent: usize, waited: usize, patience: usize }

enum Heard { More, Nothing, Done(Vec<f32>) }

impl Take {
    fn new(before: &VecDeque<f32>, keep_s: f32, patience_s: f32) -> Take { Take { sound: before.iter().skip(before.len().saturating_sub((keep_s * RATE as f32) as usize)).copied().collect(), spoken: 0, silent: 0, waited: 0, patience: (patience_s * 50.) as usize } }
    fn add(&mut self, x: &[f32], speech: bool) -> Heard {
        self.sound.extend_from_slice(x);
        if speech { (self.spoken, self.silent) = (self.spoken + 1, 0) } else { self.silent += 1 }
        self.waited += 1;
        let talked = self.spoken >= 10; // 0.2 s
        if talked && (self.silent > 40 || self.waited > 15 * 50) { return Heard::Done(std::mem::take(&mut self.sound)); }
        if !talked && self.waited > self.patience { return Heard::Nothing; }
        // Before the first word keep only the last half second.
        if self.spoken == 0 && self.sound.len() > RATE / 2 { self.sound.drain(..self.sound.len() - RATE / 2); }
        Heard::More
    }
}

/// 16-bit WAV at a good level: the microphone is quiet.
fn wav(x: &[f32]) -> Vec<u8> {
    let peak = x.iter().fold(0.01f32, |m, v| m.max(v.abs()));
    let gain = (0.7 / peak).min(30.);
    let n = (x.len() * 2) as u32;
    let mut b = Vec::with_capacity(44 + n as usize);
    b.extend_from_slice(b"RIFF"); b.extend_from_slice(&(36 + n).to_le_bytes()); b.extend_from_slice(b"WAVEfmt ");
    b.extend_from_slice(&16u32.to_le_bytes()); b.extend_from_slice(&1u16.to_le_bytes()); b.extend_from_slice(&1u16.to_le_bytes());
    b.extend_from_slice(&(RATE as u32).to_le_bytes()); b.extend_from_slice(&(RATE as u32 * 2).to_le_bytes());
    b.extend_from_slice(&2u16.to_le_bytes()); b.extend_from_slice(&16u16.to_le_bytes());
    b.extend_from_slice(b"data"); b.extend_from_slice(&n.to_le_bytes());
    for v in x { b.extend_from_slice(&((v * gain).clamp(-1., 1.) * 32767.).round().to_le_i16()); }
    b
}
trait I16 { fn to_le_i16(self) -> [u8; 2]; }
impl I16 for f32 { fn to_le_i16(self) -> [u8; 2] { (self as i16).to_le_bytes() } }

/// After its name the robot waits this long for a question, then it answers to the name.
const NAME_ONLY_S: f32 = 1.5;

/// More volume for 16-bit sound. Peaks are bent, not cut: a cut peak crackles.
fn louder(b: &mut [u8], gain: f32) {
    for s in b.chunks_exact_mut(2) {
        let v = i16::from_le_bytes([s[0], s[1]]) as f32 / 32768. * gain;
        let v = if v.abs() > 0.6 { v.signum() * (0.6 + 0.39 * ((v.abs() - 0.6) / 0.39).tanh()) } else { v };
        s.copy_from_slice(&(v * 32767.).to_le_i16());
    }
}

/// "Stop", also with the name before or after it, and nothing else.
fn only_stop(said: &str) -> bool {
    let words: Vec<String> = said.to_lowercase().split(|c: char| !c.is_alphanumeric()).filter(|w| !w.is_empty()).map(String::from).collect();
    let stop = |w: &String| ["stop", "стоп", "стій"].contains(&w.as_str());
    words.iter().any(stop) && words.iter().all(|w| stop(w) || ["hey", "hermes", "robot", "now", "гермес", "хермес"].contains(&w.as_str()))
}

/// Nothing but the name, or nothing at all.
fn only_name(said: &str) -> bool {
    said.to_lowercase().split(|c: char| !c.is_alphanumeric()).filter(|w| !w.is_empty()).all(|w| ["hey", "hi", "hello", "ok", "hermes", "гей", "привіт", "гермес", "хермес"].contains(&w))
}

/// Take the first complete sentence out of the text that has come so far.
fn sentence(text: &mut String) -> Option<String> {
    let mut chars = text.char_indices().peekable();
    while let Some((i, c)) = chars.next() {
        let end = matches!(c, '.' | '!' | '?' | '…') && chars.peek().is_some_and(|n| n.1.is_whitespace()) || c == '\n';
        if end && (i >= 12 || c == '\n') {
            let rest = text.split_off(i + c.len_utf8());
            let s = std::mem::replace(text, rest.trim_start().to_string());
            let s = s.trim().to_string();
            if s.is_empty() { return sentence(text); }
            return Some(s);
        }
    }
    None
}

fn dir() -> std::path::PathBuf { env("GO1_VOICE_DIR", "/home/pi/go1/voice").into() }
fn models() -> Result<wake::Models, wake::Fail> { wake::Models::open(&dir()) }

/// The way to the thread that tells voices apart.
struct Ears { jobs: std::sync::mpsc::Sender<speaker::Job>, found: std::sync::mpsc::Receiver<speaker::Found>, knows: bool }

struct LiveSet { url: String, key: String, model: String, voice: String, idle: Duration, budget: Duration, gain: f32, languages: String, feeling: Arc<Mutex<Option<feel::Feeling>>> }

struct Voice {
    speech_url: String, speech_key: String, stt: String, tts: String, tts_voice: String,
    greetings: Vec<String>, gain: f32, live: Option<LiveSet>,
    agent_url: String, agent_key: String, agent_model: String, session: String,
    web: ureq::Agent,
    speaker: Mutex<Option<TcpStream>>,
    /// The current turn. A turn with an older number is over and must be quiet.
    turn: AtomicU64,
    lights: Option<UdpSocket>,
    api: String,
}

fn failed(e: ureq::Error) -> String {
    match e {
        ureq::Error::Status(c, r) => format!("code {c}: {}", r.into_string().unwrap_or_default().chars().take(200).collect::<String>()),
        ureq::Error::Transport(t) => t.to_string(),
    }
}

impl Voice {
    fn light(&self, colour: &str) { if let Some(s) = &self.lights { let _ = s.send(format!("light {colour}").as_bytes()); } }
    fn live(&self, turn: u64) -> bool { self.turn.load(Ordering::SeqCst) == turn }

    /// Frame for go1-face. The lock keeps a cancelled turn from sending after the cut.
    fn send(&self, turn: Option<u64>, frame: &[&[u8]]) -> bool {
        let mut s = self.speaker.lock().unwrap();
        if turn.is_some_and(|t| !self.live(t)) { return false; }
        s.as_mut().is_some_and(|s| frame.iter().all(|b| s.write_all(b).is_ok()))
    }
    fn cut(&self) {
        self.turn.fetch_add(1, Ordering::SeqCst);
        self.send(None, &[&u32::MAX.to_le_bytes()]);
    }

    /// Stop the robot. go1d answers on this computer; no network is needed.
    fn halt(&self) {
        let r = self.api.parse().map_err(|_| std::io::ErrorKind::InvalidInput.into()).and_then(|a| TcpStream::connect_timeout(&a, Duration::from_millis(500)))
            .and_then(|mut s: TcpStream| s.write_all(b"POST /stop HTTP/1.0\r\nContent-Length: 2\r\n\r\n{}").and_then(|_| { s.set_read_timeout(Some(Duration::from_secs(1)))?; s.read(&mut [0; 64]) }));
        eprintln!("go1-voice: stop {}", if r.is_ok() { "sent" } else { "heard, but no controller runs" });
    }

    fn listen(&self, sound: &[f32]) -> Result<String, String> {
        let mark = "go1voice7d1f0c2b";
        let mut b = format!("--{mark}\r\nContent-Disposition: form-data; name=\"model\"\r\n\r\n{}\r\n--{mark}\r\nContent-Disposition: form-data; name=\"file\"; filename=\"a.wav\"\r\nContent-Type: audio/wav\r\n\r\n", self.stt).into_bytes();
        b.extend(wav(sound));
        b.extend(format!("\r\n--{mark}--\r\n").into_bytes());
        let r = self.web.post(&format!("{}/audio/transcriptions", self.speech_url)).set("Authorization", &format!("Bearer {}", self.speech_key))
            .set("Content-Type", &format!("multipart/form-data; boundary={mark}")).timeout(Duration::from_secs(20)).send_bytes(&b).map_err(failed)?;
        let v: Value = serde_json::from_reader(r.into_reader()).map_err(|e| e.to_string())?;
        Ok(v["text"].as_str().unwrap_or("").trim().to_string())
    }

    /// Say one sentence. Returns the length in seconds.
    fn say(&self, turn: u64, text: &str) -> Result<f32, String> {
        let mut q = json!({ "model": self.tts, "input": text, "response_format": "pcm" });
        if !self.tts_voice.is_empty() { q["voice"] = json!(self.tts_voice); }
        let r = self.web.post(&format!("{}/audio/speech", self.speech_url)).set("Authorization", &format!("Bearer {}", self.speech_key))
            .set("Content-Type", "application/json").timeout(Duration::from_secs(30)).send_string(&q.to_string()).map_err(failed)?;
        let mut r = r.into_reader();
        let (mut b, mut have, mut all) = ([0u8; 4800], 0, 0);
        loop {
            let n = r.read(&mut b[have..]).map_err(|e| e.to_string())?;
            have += n;
            if have == b.len() || n == 0 {
                let whole = have & !1;
                if self.gain != 1. { louder(&mut b[..whole], self.gain); }
                if whole > 0 && !self.send(Some(turn), &[&(whole as u32).to_le_bytes(), &b[..whole]]) { return Ok(all as f32 / 48000.); }
                all += whole;
                have = 0;
            }
            if n == 0 { return Ok(all as f32 / 48000.); }
        }
    }

    /// Ask the agent; `each` gets every sentence as soon as it is complete.
    fn ask(&self, turn: u64, text: &str, mut each: impl FnMut(String)) -> Result<(), String> {
        let q = json!({ "model": self.agent_model, "stream": true, "messages": [{ "role": "user", "content": text }] });
        let r = self.web.post(&format!("{}/chat/completions", self.agent_url)).set("Authorization", &format!("Bearer {}", self.agent_key))
            .set("Content-Type", "application/json").set("X-Hermes-Session-Id", &self.session).timeout(Duration::from_secs(180)).send_string(&q.to_string()).map_err(failed)?;
        let (mut text, mut named) = (String::new(), false);
        for l in BufReader::new(r.into_reader()).lines() {
            let l = l.map_err(|e| e.to_string())?;
            if !self.live(turn) { return Ok(()); }
            if l.is_empty() { named = false; }
            // Named events are progress of tools. The agent says a sentence before it uses one: speak it now.
            if l.starts_with("event:") { named = true; if !text.trim().is_empty() { each(std::mem::take(&mut text).trim().to_string()); } continue; }
            let Some(d) = l.strip_prefix("data:").filter(|_| !named) else { continue };
            let Ok(v) = serde_json::from_str::<Value>(d) else { continue };
            if let Some(t) = v["choices"][0]["delta"]["content"].as_str() { text.push_str(t); }
            while let Some(s) = sentence(&mut text) { each(s); }
        }
        if !text.trim().is_empty() { each(text.trim().to_string()); }
        Ok(())
    }

    /// From sound to the spoken answer. Returns when the robot has finished speaking.
    fn turn(self: &Arc<Self>, turn: u64, sound: Vec<f32>, called: bool) {
        self.light("5020ff"); // thinking
        let start = Instant::now();
        let since = || start.elapsed().as_secs_f32();
        let said = match self.listen(&sound) { Ok(t) => t, Err(e) => { eprintln!("go1-voice: speech to text: {e}"); return self.excuse(turn); } };
        eprintln!("go1-voice: {:.1} s heard {said:?}", since());
        if !self.live(turn) { return; }
        if called && only_name(&said) { return self.greet(turn); }
        if !said.chars().any(char::is_alphanumeric) { return; }
        // A plain "stop" does not wait for the agent.
        if only_stop(&said) { return self.halt(); }
        // Speaking in its own thread: the next sentence is made while this one plays.
        let (tx, rx) = std::sync::mpsc::channel::<String>();
        let me = self.clone();
        let mouth = std::thread::spawn(move || {
            let mut end = Instant::now();
            let mut first = true;
            for s in rx {
                match me.say(turn, &s) {
                    Ok(secs) => {
                        if first { eprintln!("go1-voice: {:.1} s first sentence spoken", start.elapsed().as_secs_f32()); first = false; me.light("00c060"); }
                        end = end.max(Instant::now() - Duration::from_secs_f32(secs.min(0.3))) + Duration::from_secs_f32(secs);
                    }
                    Err(e) => eprintln!("go1-voice: text to speech: {e}"),
                }
            }
            me.send(Some(turn), &[&0u32.to_le_bytes()]);
            while Instant::now() < end + Duration::from_millis(300) && me.live(turn) { std::thread::sleep(Duration::from_millis(20)); }
        });
        let r = self.ask(turn, &said, |s| { eprintln!("go1-voice: {:.1} s says {s:?}", since()); let _ = tx.send(s); });
        drop(tx);
        let _ = mouth.join();
        if let Err(e) = r { eprintln!("go1-voice: agent: {e}"); self.excuse(turn); }
    }

    /// Somebody said only the name: answer, then listen.
    fn greet(&self, turn: u64) {
        let Some(text) = self.greetings.get(turn as usize % self.greetings.len().max(1)) else { return };
        eprintln!("go1-voice: only the name, says {text:?}");
        let start = Instant::now();
        match self.say(turn, text) {
            Ok(secs) => {
                self.send(Some(turn), &[&0u32.to_le_bytes()]);
                // The sound comes faster than it plays: wait until the speaker is quiet.
                let end = start + Duration::from_secs_f32(secs + 0.9);
                while Instant::now() < end && self.live(turn) { std::thread::sleep(Duration::from_millis(20)); }
            }
            Err(e) => { eprintln!("go1-voice: text to speech: {e}"); self.excuse(turn); }
        }
    }

    /// Something does not answer: two low tones, which need no network.
    fn excuse(&self, turn: u64) {
        if !self.live(turn) { return; }
        self.light("ff3000");
        if let Some(s) = &self.lights { let _ = s.send(b"sound low"); }
        std::thread::sleep(Duration::from_secs(1));
    }
}

fn main() {
    if let [_, cmd, files @ ..] = &std::env::args().collect::<Vec<_>>()[..] {
        if cmd == "try" { return bench(files); }
        if cmd == "who" { return compare(files); }
        if cmd == "echo" { return echo(&files[0]); }
        if cmd == "words" { return test_words(files); }
        if cmd == "ears" { return test_ears(files[0].parse().expect("seconds"), files.get(1)); }
    }
    let need = |k: &str| std::env::var(k).ok().filter(|v| !v.is_empty()).unwrap_or_else(|| { eprintln!("go1-voice: {k} is not set"); std::process::exit(78) });
    let trim = |s: String| s.trim_end_matches('/').to_string();
    let quit = |e: wake::Fail| -> ! { eprintln!("go1-voice: {e}"); std::process::exit(78) };
    let models = models().unwrap_or_else(|e| quit(e));
    let mut ears = wake::Wake::open(&models).unwrap_or_else(|e| quit(e));
    let mut who = match speaker::Speaker::open(&models, &dir()) {
        Ok(s) => { let knows = s.knows(); eprintln!("go1-voice: {}", if knows { "knows the owner's voice" } else { "does not know the owner's voice yet" }); let (jobs, found) = s.work(); Some(Ears { jobs, found, knows }) }
        Err(e) => { eprintln!("go1-voice: does not tell voices apart: {e}"); None }
    };
    let face = env("GO1_FACE", "192.168.123.13:8017");
    let lights = UdpSocket::bind("0.0.0.0:0").and_then(|s| s.connect(&face).map(|_| s)).ok();
    let day = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs() / 86400);
    let v = Arc::new(Voice {
        speech_url: trim(env("SPEECH_URL", "https://api.deepinfra.com/v1/openai")), speech_key: need("SPEECH_KEY"),
        stt: env("STT_MODEL", "openai/whisper-large-v3"), tts: env("TTS_MODEL", "Qwen/Qwen3-TTS"), tts_voice: env("TTS_VOICE", ""),
        live: std::env::var("LIVE_KEY").ok().filter(|k| !k.is_empty()).map(|key| LiveSet {
            languages: env("LIVE_LANGUAGES", "en-US"), feeling: feel::watch(env("GO1_API", "127.0.0.1:8000"), env("LIVE_EYES", "1") != "0"),
            gain: env("LIVE_GAIN", "1").parse().unwrap_or(1.),
            url: env("LIVE_URL", live::URL), key, model: env("LIVE_MODEL", "gemini-live-1"), voice: env("LIVE_VOICE", "Algenib"),
            idle: Duration::from_secs(env("LIVE_IDLE_S", "8").parse().unwrap_or(8)), budget: Duration::from_secs(60 * env("LIVE_MINUTES", "60").parse().unwrap_or(60)),
        }),
        gain: env("TTS_GAIN", "1").parse().unwrap_or(1.),
        greetings: env("GREETINGS", "Yes? I am listening.").split('|').map(|g| g.trim().to_string()).filter(|g| !g.is_empty()).collect(),
        agent_url: trim(need("AGENT_URL")), agent_key: need("AGENT_KEY"), agent_model: env("AGENT_MODEL", "hermes-agent"), session: format!("go1-voice-{day}"),
        web: ureq::AgentBuilder::new().timeout_connect(Duration::from_secs(5)).build(),
        speaker: Mutex::new(None), turn: AtomicU64::new(0), lights, api: env("GO1_API", "127.0.0.1:8000"),
    });
    let audio = env("GO1_VOICE_AUDIO", "192.168.123.13:8018");
    loop {
        match TcpStream::connect(&audio) {
            Ok(s) => {
                eprintln!("go1-voice: listening for the wake word");
                *v.speaker.lock().unwrap() = s.try_clone().ok();
                let e = converse(&v, &mut ears, &mut who, s);
                eprintln!("go1-voice: sound ended: {e}");
                v.cut();
                *v.speaker.lock().unwrap() = None;
            }
            Err(e) => eprintln!("go1-voice: {audio}: {e}"),
        }
        std::thread::sleep(Duration::from_secs(2));
    }
}

/// go1-voice try FILE...: the best scores in raw 16-bit 16 kHz recordings, and the time for one second of sound.
fn bench(files: &[String]) {
    let mut ears = wake::Wake::open(&models().expect("models")).expect("models");
    for f in files {
        let b = std::fs::read(f).expect("file");
        let x: Vec<f32> = b.chunks_exact(2).map(|b| i16::from_le_bytes([b[0], b[1]]) as f32 / 32768.).collect();
        let (mut wake, mut stop, mut talk, mut last, t) = (0f32, 0f32, 0, wake::Scores::default(), Instant::now());
        for p in x.chunks_exact(PIECE) {
            talk += (ears.speech(p).expect("speech") > 0.4) as usize;
            if let Some(s) = ears.hear(p).expect("phrases") { (wake, stop, last) = (wake.max(s.wake.min(last.wake)), stop.max(s.stop.min(last.stop)), s); }
        }
        println!("{f} wake {wake:.2} stop {stop:.2} speech {:.2} s, {:.0} ms for 1 s", talk as f32 / 50., t.elapsed().as_secs_f32() * 1e3 * RATE as f32 / x.len() as f32);
    }
}

/// go1-voice ears SECONDS [FILE]: what the detectors make of the microphone now, or of a raw 16-bit 16 kHz file, in several ways
/// of preparing the sound: seconds of speech / best score of the name. Keeps no sound.
fn test_ears(seconds: usize, file: Option<&String>) {
    let mut mic: Box<dyn Read> = match file {
        Some(f) => Box::new(std::fs::File::open(f).expect("file")),
        None => Box::new(TcpStream::connect(env("GO1_VOICE_AUDIO", "192.168.123.13:8018")).expect("go1-face")),
    };
    const WAYS: [&str; 4] = ["level .02", "no reset", "level .07", "to live"];
    let m = models().expect("models");
    let mut w: Vec<wake::Wake> = WAYS.iter().map(|_| wake::Wake::open(&m).expect("models")).collect();
    let mut l = [0.02, NOISE, NOISE, 0.02].map(live::Level::above);
    w[1].forget = false;
    let (mut quiet, mut raw) = (live::Echo::new(true), [0u8; PIECE * 2]); // "to live": with noise removal, as for the voice model
    let (mut now, mut sum, mut calls, mut db) = ([[0f32; 2]; 4], [0f32; 4], [0; 4], 0f32);
    let (mut last, mut names, mut heard, mut rest) = ([[0f32; 2]; 4], [Name::default(); 4], [const { VecDeque::new() }; 4], [0usize; 4]);
    println!("   s level | {}", WAYS.map(|n| format!("{n:10}")).join(" "));
    for i in 0..seconds * 50 {
        if mic.read_exact(&mut raw).is_err() { break; }
        let x: Vec<f32> = raw.chunks_exact(2).map(|b| i16::from_le_bytes([b[0], b[1]]) as f32 / 32768.).collect();
        db += x.iter().map(|v| v * v).sum::<f32>();
        let still = [0.; PIECE * 3 / 2];
        let (n, x) = (lift(&quiet.clean(&still, &x)), lift(&x));
        let ways = [l[0].set(&x), l[1].set(&x), l[2].set(&x), l[3].set(&n)];
        for (k, y) in ways.iter().enumerate() {
            let speech = w[k].speech(y).expect("speech") > 0.4;
            (now[k][0], sum[k]) = (now[k][0] + speech as u8 as f32 / 50., sum[k] + speech as u8 as f32 / 50.);
            heard[k].push_back(speech);
            if heard[k].len() > 75 { heard[k].pop_front(); }
            rest[k] = rest[k].saturating_sub(1);
            let voice = heard[k].iter().filter(|v| **v).count() as f32 / 50.;
            let mut called = false;
            if let Some(s) = w[k].hear(y).expect("phrases") {
                now[k][1] = now[k][1].max(s.wake);
                called = rest[k] == 0 && name_called(s.wake, last[k][0], last[k][1], voice);
                last[k] = [s.wake, last[k][0]];
            }
            if names[k].step(called, voice) { (calls[k], rest[k]) = (calls[k] + 1, 50); }
        }
        if i % 50 == 49 {
            println!("{:4} {:5.0} | {}", i / 50 + 1, 10. * (db / 16000. + 1e-9).log10(), now.map(|b| format!("{:.2} {:.2} ", b[0], b[1])).join(" "));
            (now, db) = ([[0.; 2]; 4], 0.);
        }
    }
    println!("speech s   | {}\ncalls      | {}", sum.map(|v| format!("{v:10.1}")).join(" "), calls.map(|v| format!("{v:10}")).join(" "));
}

/// go1-voice words FILE...: what the speech service understands of raw 16-bit 16 kHz recordings, with and without the noise filter.
fn test_words(files: &[String]) {
    std::thread::scope(|t| for f in files { for (way, filter) in [("filter", true), ("no filter", false)] { t.spawn(move || {
        let raw = std::fs::read(f).expect("file");
        let (up, down) = live::start(env("LIVE_URL", live::URL), env("LIVE_KEY", ""), env("LIVE_MODEL", "gemini-live-1"), env("LIVE_VOICE", "Algenib"), env("LIVE_LANGUAGES", "en-US"));
        let (mut e, mut l, mut text, begin) = (live::Echo::new(filter), live::Level::new(), String::new(), Instant::now());
        for i in 0..raw.len() / (PIECE * 2) + 200 { // 4 s more for the answer
            let x: Vec<f32> = raw.chunks_exact(PIECE * 2).nth(i).map_or(vec![0.; PIECE], |b| b.chunks_exact(2).map(|b| i16::from_le_bytes([b[0], b[1]]) as f32 / 32768.).collect());
            let _ = up.send(live::Up::Sound(l.set(&lift(&e.clean(&[0.; PIECE * 3 / 2], &x)))));
            while let Ok(d) = down.try_recv() { match d { live::Down::Heard(h) => text.push_str(&h), live::Down::Gone(w) => text.push_str(&format!("[ended: {w}]")), _ => {} } }
            std::thread::sleep((begin + Duration::from_millis(20 * (i as u64 + 1))).saturating_duration_since(Instant::now()));
        }
        println!("{:24} {way:9} {:?}", f.rsplit('/').next().unwrap_or(f), text.trim());
    }); } });
}

/// go1-voice who FILE...: how alike the voices in raw 16-bit 16 kHz recordings are. Same person: above 0.5.
fn compare(files: &[String]) {
    let mut s = speaker::Speaker::open(&models().expect("models"), &dir()).expect("speaker.onnx");
    let all: Vec<Vec<f32>> = files.iter().map(|f| {
        let x: Vec<f32> = std::fs::read(f).expect("file").chunks_exact(2).map(|b| i16::from_le_bytes([b[0], b[1]]) as f32 / 32768.).collect();
        let (t, v) = (Instant::now(), s.voice(&x).expect("voice"));
        println!("{f}: {:.1} s of sound, {:.0} ms, starts {:.4} {:.4} {:.4}", x.len() as f32 / RATE as f32, t.elapsed().as_secs_f32() * 1e3, v[0], v[1], v[2]);
        v
    }).collect();
    for a in &all { println!("{}", all.iter().map(|b| format!("{:6.2}", a.iter().zip(b).map(|(a, b)| a * b).sum::<f32>())).collect::<String>()); }
}

/// go1-voice echo FILE: play raw 24 kHz speech and print how much of it is left in the microphone. Records nothing.
/// go1-voice must not run at the same time.
fn echo(file: &str) {
    let b = std::fs::read(file).expect("file");
    let gain = env("TTS_GAIN", "1").parse().unwrap_or(1.);
    let mut s = TcpStream::connect(env("GO1_VOICE_AUDIO", "192.168.123.13:8018")).expect("go1-face");
    let mut ears = wake::Wake::open(&models().expect("models")).expect("models");
    let (mut e, mut raw, mut busy) = (live::Echo::new(true), [0u8; PIECE * 2], Duration::ZERO);
    let db = |x: f64, n: usize| 10. * (x / n.max(1) as f64 + 1e-12).log10();
    // One second of silence, the speech, one second of silence.
    let sound: Vec<u8> = [vec![0; 48000], b, vec![0; 48000]].concat();
    let (mut a, mut c, mut n, mut talk) = (0f64, 0f64, 0, 0);
    println!("second  microphone dB  cleaned dB  taken for speech");
    for (i, p) in sound.chunks_exact(PIECE * 3).enumerate() {
        s.read_exact(&mut raw).expect("microphone");
        let mut p = p.to_vec();
        louder(&mut p, gain);
        s.write_all(&(p.len() as u32).to_le_bytes()).and_then(|_| s.write_all(&p)).expect("speaker");
        let played: Vec<f32> = p.chunks_exact(2).map(|b| i16::from_le_bytes([b[0], b[1]]) as f32 / 32768.).collect();
        let x: Vec<f32> = raw.chunks_exact(2).map(|b| i16::from_le_bytes([b[0], b[1]]) as f32 / 32768.).collect();
        let t = Instant::now();
        let y = e.clean(&played, &x);
        busy += t.elapsed();
        talk += (ears.speech(&y).expect("speech") > 0.4) as usize;
        a += x.iter().map(|v| (v * v) as f64).sum::<f64>(); c += y.iter().map(|v| (v * v) as f64).sum::<f64>(); n += x.len();
        if i % 50 == 49 { println!("{:5}   {:8.1}   {:8.1}   {:3} %", i / 50 + 1, db(a, n), db(c, n), talk * 2); (a, c, n, talk) = (0., 0., 0, 0); }
    }
    println!("echo canceller: {:.1} ms for 1 s of sound", busy.as_secs_f64() * 1e3 / (sound.len() as f64 / 48000.));
}

/// A live conversation, seen from the microphone loop. `step` runs once for each 20 ms of sound, so the speaker keeps the
/// pace of the microphone and the echo canceller always knows what was played.
struct Talk {
    up: std::sync::mpsc::Sender<live::Up>, down: std::sync::mpsc::Receiver<live::Down>,
    turn: u64, play: VecDeque<u8>, echo: live::Echo, ears: live::Echo, clear: Vec<f32>, level: live::Level,
    heard_s: f32, loud: f32, own: f32, begin: Instant, active: Instant, spoke: Instant, ready: bool, greeted: bool, asked: Arc<AtomicU64>, answers: (std::sync::mpsc::Sender<live::Up>, std::sync::mpsc::Receiver<live::Up>), next: Option<live::Up>, sounded: Instant, heard: String, said: String,
    ear: speaker::Ear, speaks: Option<speaker::Who>, learn: Option<Vec<f32>>, felt: Instant, owed: Instant,
}

impl Talk {
    fn start(v: &Voice, set: &LiveSet, who: &Option<Ears>, before: &VecDeque<f32>) -> Talk {
        let (up, down) = live::start(set.url.clone(), set.key.clone(), set.model.clone(), set.voice.clone(), set.languages.clone());
        let (now, mut level) = (Instant::now(), live::Level::new());
        if let Some(e) = who { while e.found.try_recv().is_ok() {} } // of the last conversation
        let sound = live::Up::Sound(level.set(&before.iter().copied().collect::<Vec<_>>()));
        let mut t = Talk { up, down, turn: v.turn.fetch_add(1, Ordering::SeqCst) + 1, play: VecDeque::new(), echo: live::Echo::new(true), ears: live::Echo::new(false), clear: vec![], level,
            heard_s: 0., loud: 0., own: 0., begin: now, active: now, spoke: now, ready: false, greeted: false, asked: Arc::default(), answers: std::sync::mpsc::channel(), next: None, sounded: now, heard: String::new(), said: String::new(),
            ear: Default::default(), speaks: None, learn: None, felt: now, owed: now };
        t.feel(set); // before the question
        let _ = t.up.send(sound);
        t
    }

    /// Give the newest feeling to the voice model.
    fn feel(&mut self, set: &LiveSet) {
        self.felt = Instant::now();
        let Some(f) = set.feeling.lock().unwrap().clone() else { return };
        eprintln!("go1-voice: {:.1} s feels {:?}, {} pictures", self.begin.elapsed().as_secs_f32(), f.body, f.pictures.len());
        let _ = self.up.send(live::Up::Feel(f));
    }

    /// Play the next piece and take it out of the microphone. For the voice model it goes to `clear`, for the own ears it returns.
    fn sound(&mut self, v: &Voice, x: &[f32]) -> Vec<f32> {
        let mut b = [0u8; PIECE * 3];
        let n = self.play.len().min(b.len()) & !1;
        for (b, p) in b.iter_mut().zip(self.play.drain(..n)) { *b = p; }
        if n > 0 {
            (self.active, self.sounded) = (Instant::now(), Instant::now());
            louder(&mut b, v.live.as_ref().map_or(1., |l| l.gain));
            self.own = self.own.max((x.iter().map(|v| v * v).sum::<f32>() / x.len() as f32).sqrt());
        }
        v.send(Some(self.turn), &[&(b.len() as u32).to_le_bytes(), &b]);
        let played: Vec<f32> = b.chunks_exact(2).map(|b| i16::from_le_bytes([b[0], b[1]]) as f32 / 32768.).collect();
        self.clear = lift(&self.echo.clean(&played, x));
        self.ears.clean(&played, x)
    }

    fn log(&mut self) {
        for (who, t) in [("heard", &mut self.heard), ("says", &mut self.said)] {
            if !t.trim().is_empty() { eprintln!("go1-voice: {:.1} s {who} {:?}", self.begin.elapsed().as_secs_f32(), t.trim()); }
            t.clear();
        }
    }

    /// Who speaks? Tells the voice model when that changes.
    fn know(&mut self, e: &mut Ears, clean: &[f32], speech: bool) {
        let speech = speech && self.play.is_empty();
        if let Some(l) = &mut self.learn {
            if speech { l.extend_from_slice(clean); self.active = Instant::now(); }
            if l.len() >= speaker::LEARN_S * RATE { let _ = e.jobs.send(speaker::Job::Learn(self.learn.take().unwrap())); }
        } else if let Some(x) = self.ear.add(clean, speech).filter(|_| e.knows) { let _ = e.jobs.send(speaker::Job::Judge(x)); }
        while let Ok(f) = e.found.try_recv() {
            match f {
                speaker::Found::Voice(w, score) => {
                    eprintln!("go1-voice: {:.1} s voice {w:?} {score:.2}", self.begin.elapsed().as_secs_f32());
                    // One doubtful sentence does not change who it is.
                    if w == speaker::Who::Unsure || self.speaks == Some(w) { continue; }
                    self.speaks = Some(w);
                    let _ = self.up.send(live::Up::Note(if w == speaker::Who::Owner { "[your owner is speaking]" } else { "[someone else is speaking]" }.into()));
                }
                speaker::Found::Learned(ok) => {
                    eprintln!("go1-voice: owner's voice {}", if ok { "learned" } else { "not learned: more than one voice, or too much noise" });
                    if ok { (e.knows, self.speaks) = (true, Some(speaker::Who::Owner)); }
                    self.owed = Instant::now();
                    let _ = self.up.send(live::Up::Tell(if ok { "[You have learned your owner's voice. Tell them.]" } else { "[Learning failed: too much noise or several voices. Tell them to try again in a quieter place.]" }.into()));
                }
            }
        }
    }

    /// Some(why) when the conversation is over.
    fn step(&mut self, v: &Arc<Voice>, set: &LiveSet, who: &mut Option<Ears>, clean: &[f32], speech: bool) -> Option<String> {
        let now = Instant::now();
        if speech {
            self.spoke = now;
            self.heard_s += 0.02;
            self.loud = self.loud.max((self.clear.iter().map(|v| v * v).sum::<f32>() / self.clear.len() as f32).sqrt());
        }
        let _ = self.up.send(live::Up::Sound(self.level.set(&self.clear)));
        if let Some(e) = who { self.know(e, clean, speech); }
        while let Ok(m) = self.down.try_recv() {
            self.active = now;
            match m {
                live::Down::Ready => { self.ready = true; eprintln!("go1-voice: {:.1} s live", self.begin.elapsed().as_secs_f32()); }
                live::Down::Sound(b) => { self.greeted = true; if self.play.is_empty() { self.log(); v.light("00c060"); } self.play.extend(b); }
                live::Down::Cut => { self.owed = now; eprintln!("go1-voice: {:.1} s interrupted, {:.1} s not said", self.begin.elapsed().as_secs_f32(), self.play.len() as f32 / 48000.); self.play.clear(); self.log(); v.light("0080ff"); }
                live::Down::Heard(t) => {
                    self.greeted |= !only_name(&t);
                    self.heard.push_str(&t);
                    if only_stop(&self.heard) { self.log(); return Some("stop".into()); }
                }
                live::Down::Said(t) => self.said.push_str(&t),
                live::Down::Call { id, name, request } => {
                    self.log();
                    self.owed = now;
                    let said = match TOOLS.iter().find(|t| t.name == name) { Some(t) => (t.run)(self, v, who, &id, request), None => Some("I have no such tool.".into()) };
                    if let Some(text) = said { let _ = self.up.send(live::Up::Answer { id, name, text }); }
                }
                live::Down::Gone(why) => { self.log(); return Some(why); }
            }
        }
        // An answer of the brain waits for a pause. Given into speech, the voice model sometimes lost it.
        if self.next.is_none() { self.next = self.answers.1.try_recv().ok(); }
        if self.next.is_some() {
            self.active = now;
            if self.play.is_empty() && self.sounded.elapsed() > Duration::from_millis(400) && self.spoke.elapsed() > Duration::from_millis(600) { self.owed = now; let _ = self.up.send(self.next.take().unwrap()); }
        }
        // After each own speech look and feel again. Only while the model owes nobody an answer: it would end that answer.
        if self.ready && self.play.is_empty() && self.sounded > self.spoke.max(self.owed).max(self.felt) && self.sounded.elapsed() > Duration::from_millis(400)
            && self.asked.load(Ordering::SeqCst) == 0 && self.next.is_none() { self.feel(set); }
        // Only the name was said: answer to it, once. While somebody still speaks, wait. After more speech than the end of the name a
        // question was asked, and its answer is on the way: a greeting would replace it, so wait much longer.
        let patience = Duration::from_millis(if self.heard_s < 0.4 { 1200 } else { 4500 });
        if self.ready && !self.greeted && self.begin.elapsed() > Duration::from_millis(2200) && self.spoke.elapsed() > patience {
            self.greeted = true;
            self.owed = now;
            eprintln!("go1-voice: {:.1} s only the name", self.begin.elapsed().as_secs_f32());
            let _ = self.up.send(live::Up::Tell("[Your owner or somebody else called your name and waits. Answer in two to five words, as a greeting.]".into()));
        }
        if self.asked.load(Ordering::SeqCst) > 0 || !self.ready { self.active = now; }
        // Speech nearby keeps it open a little longer, but talk of other people must not keep it open for ever.
        let quiet = self.active.elapsed();
        if quiet > set.idle && (self.spoke.elapsed() > Duration::from_secs(2) || quiet > set.idle * 3) { self.log(); return Some("silence".into()); }
        (self.begin.elapsed() > Duration::from_secs(600)).then(|| "10 minutes".into())
    }
}

/// Everything the fast voice can do itself, one entry each. The rest it asks of the brain.
pub struct Tool {
    pub name: &'static str,
    pub about: &'static str,
    /// What to give it, in words. None: nothing.
    pub input: Option<&'static str>,
    /// Some: the answer. None: the answer comes later, and the talk goes on.
    run: fn(&mut Talk, &Arc<Voice>, &mut Option<Ears>, &str, String) -> Option<String>,
}

pub const TOOLS: [Tool; 3] = [
    Tool { name: "ask_brain", input: Some("The order or question, complete"), run: Talk::ask_brain,
        about: "Your slow, smart brain. Moves the body, remembers, searches, knows facts. Not for what you see or feel now." },
    Tool { name: "stop", input: None, run: |_, v, _, _, _| { v.halt(); Some("stopped".into()) },
        about: "Stops every movement of the body now." },
    Tool { name: "learn_voice", input: None, run: Talk::learn_voice,
        about: "Learns the voice of the person who speaks now as the voice of the owner." },
];

impl Talk {
    fn learn_voice(&mut self, _: &Arc<Voice>, who: &mut Option<Ears>, _: &str, _: String) -> Option<String> {
        let text = match who {
            None => "Your ears have no model for voices.".into(),
            Some(e) if e.knows && self.speaks != Some(speaker::Who::Owner) => "Refused: you know your owner's voice, and this is not it for sure.".into(),
            Some(_) => { self.learn = Some(vec![]); format!("Listening. {} seconds of speech are needed. Keep them talking with short questions. You will be told when it is done.", speaker::LEARN_S) }
        };
        eprintln!("go1-voice: learn_voice: {text}");
        Some(text)
    }

    /// The brain gets the request with a note who speaks. It thinks in its own thread.
    fn ask_brain(&mut self, v: &Arc<Voice>, who: &mut Option<Ears>, id: &str, request: String) -> Option<String> {
        let note = who.as_ref().filter(|e| e.knows).map_or("", |_| match self.speaks {
            Some(speaker::Who::Owner) => "[The owner speaks.] ",
            Some(_) => "[Someone else speaks, not the owner.] ",
            None => "[Not sure who speaks.] ",
        });
        let request = format!("{note}{request}");
        eprintln!("go1-voice: {:.1} s asks the brain {request:?}", self.begin.elapsed().as_secs_f32());
        v.light("5020ff");
        self.asked.fetch_add(1, Ordering::SeqCst);
        let (v, answers, asked, turn, begin, id) = (v.clone(), self.answers.0.clone(), self.asked.clone(), self.turn, self.begin, id.to_string());
        std::thread::spawn(move || {
            let mut text = String::new();
            let r = v.ask(turn, &request, |s| { text.push_str(&s); text.push(' '); });
            if let Err(e) = r { eprintln!("go1-voice: agent: {e}"); text.push_str("The brain does not answer."); }
            eprintln!("go1-voice: {:.1} s brain {text:?}", begin.elapsed().as_secs_f32());
            let _ = answers.send(live::Up::Answer { id, name: "ask_brain".into(), text });
            asked.fetch_sub(1, Ordering::SeqCst);
        });
        None
    }
}

/// Listen until the connection breaks.
fn converse(v: &Arc<Voice>, ears: &mut wake::Wake, who: &mut Option<Ears>, mut mic: TcpStream) -> std::io::Error {
    let _ = mic.set_read_timeout(Some(Duration::from_secs(3)));
    let mut take = None::<Take>;
    let mut called = false; // by name, and nothing said yet
    let (mut last, mut older, mut quiet) = (wake::Scores::default(), wake::Scores::default(), Instant::now());
    let mut busy: Option<std::thread::JoinHandle<()>> = None;
    let (mut voices, mut level) = (VecDeque::new(), live::Level::above(NOISE));
    let mut name = Name::default();
    let mut before = VecDeque::new();
    let mut raw = [0u8; PIECE * 2];
    let mut talk = None::<Talk>;
    let (mut used, mut day, mut broken) = (Duration::ZERO, Instant::now(), None::<Instant>);
    loop {
        if let Err(e) = mic.read_exact(&mut raw) { return e; }
        let mut x: Vec<f32> = raw.chunks_exact(2).map(|b| i16::from_le_bytes([b[0], b[1]]) as f32 / 32768.).collect();
        if let Some(t) = &mut talk { x = t.sound(v, &x); }
        // People are often quieter than the voices of the training: without the level "Hey Hermes" from across the room scored 0.03, with it 0.6.
        x = level.set(&lift(&x));
        let (speech, said) = match ears.speech(&x).and_then(|s| Ok((s, ears.hear(&x)?))) { Ok(r) => r, Err(e) => return std::io::Error::other(e.to_string()) };
        let speech = speech > 0.4;
        voices.push_back(speech);
        if voices.len() > 75 { voices.pop_front(); }
        let voice = voices.iter().filter(|v| **v).count() as f32 / 50.;
        // A phrase counts once. For stop, two of three steps of 80 ms must agree: one may dip in the noise.
        let (mut phrase, mut called_now) = (None, false);
        if let Some(s) = said {
            if s.wake.max(s.stop) > 0.1 { eprintln!("go1-voice: phrase? wake {:.2} stop {:.2} voice {voice:.1} s", s.wake, s.stop); }
            if quiet.elapsed() > Duration::from_secs(1) {
                if s.stop > STOP_AT && last.stop.max(older.stop) > STOP_AT { phrase = Some("stop") } else { called_now = s.wake > s.stop && name_called(s.wake, last.wake, older.wake, voice); }
            }
            (older, last) = (last, s);
        }
        if name.step(called_now, voice) && phrase.is_none() { phrase = Some("wake"); }
        if phrase.is_some() { quiet = Instant::now(); }
        let mut over = None;
        if let (Some(t), Some(set)) = (&mut talk, &v.live) {
            over = if phrase == Some("stop") { Some("stop".into()) } else { t.step(v, set, who, &x, speech) };
            if over.is_none() { continue; }
        }
        if let (Some(why), Some(t)) = (over, talk.take()) {
            used += t.begin.elapsed();
            eprintln!("go1-voice: live conversation over after {:.0} s: {why}. Speech {:.1} s, loudest {:.0} dB; own voice in the microphone {:.0} dB", t.begin.elapsed().as_secs_f32(), t.heard_s, 20. * (t.loud + 1e-6).log10(), 20. * (t.own + 1e-6).log10());
            v.cut();
            v.light("auto");
            (before, quiet) = (VecDeque::new(), Instant::now());
            if why == "stop" { v.halt(); } else if !t.ready { broken = Some(Instant::now()); v.excuse(v.turn.load(Ordering::SeqCst)); }
            continue;
        }
        if day.elapsed() > Duration::from_secs(86400) { (used, day) = (Duration::ZERO, Instant::now()); }
        match phrase {
            Some("stop") => { v.cut(); v.halt(); (take, busy) = (None, None); v.light("auto"); }
            Some("wake") => {
                eprintln!("go1-voice: wake word, voice {voice:.1} s");
                v.cut();
                if let Some(set) = v.live.as_ref().filter(|s| used < s.budget && broken.is_none_or(|b| b.elapsed() > Duration::from_secs(60))) {
                    (talk, take, busy) = (Some(Talk::start(v, set, who, &before)), None, None);
                    v.light("0080ff");
                    continue;
                }
                (take, busy, called) = (Some(Take::new(&before, 1.6, NAME_ONLY_S)), None, true); // with the name: the phrase is found late, and the next words may have begun
                v.light("0080ff");
                continue;
            }
            _ => {}
        }
        if let Some(t) = &mut take {
            match t.add(&x, speech) {
                Heard::More => {}
                Heard::Nothing if called => {
                    (take, called) = (None, false);
                    let (me, turn) = (v.clone(), v.turn.fetch_add(1, Ordering::SeqCst) + 1);
                    busy = Some(std::thread::spawn(move || me.greet(turn)));
                }
                Heard::Nothing => { eprintln!("go1-voice: nothing said"); take = None; v.light("auto"); }
                Heard::Done(sound) => {
                    let (me, turn, name) = (v.clone(), v.turn.fetch_add(1, Ordering::SeqCst) + 1, called);
                    (take, called) = (None, false);
                    busy = Some(std::thread::spawn(move || me.turn(turn, sound, name)));
                }
            }
        } else if busy.as_ref().is_some_and(|b| b.is_finished()) {
            // Go on talking without the wake word.
            busy = None;
            take = Some(Take::new(&before, 0.7, 6.));
            v.light("0080ff");
        }
        before.extend(&x);
        while before.len() > RATE * 16 / 10 { before.pop_front(); }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_name_needs_a_voice() {
        let mut n = Name::default();
        assert!(!n.step(true, 0.) && (0..60).all(|_| !n.step(false, 0.)), "noise");
        assert!(!n.step(false, 1.), "a voice much later is no call");
        assert!(!n.step(true, 0.) && !n.step(false, 0.05) && n.step(false, 0.1) && !n.step(false, 0.5), "a voice just after, once");
        assert!(n.step(true, 0.3), "a voice before");
    }

    #[test]
    fn sentences_as_they_come() {
        let mut t = String::from("I will stand up. Then I walk 1.5 met");
        assert_eq!(sentence(&mut t).as_deref(), Some("I will stand up."));
        assert_eq!(sentence(&mut t), None);
        t.push_str("ers! Yes");
        assert_eq!(sentence(&mut t).as_deref(), Some("Then I walk 1.5 meters!"));
        assert_eq!((sentence(&mut t), &t[..]), (None, "Yes"));
        let mut t = String::from("\n\nПривіт, Андрію!\nТак");
        assert_eq!(sentence(&mut t).as_deref(), Some("Привіт, Андрію!"));
    }

    #[test]
    fn stop_with_the_name_is_stop() {
        for s in ["Stop.", "Hermes, stop!", "Hey Hermes, stop, stop.", "Стоп!"] { assert!(only_stop(s), "{s}"); }
        for s in ["Hermes.", "", "Do not stop.", "Where is the bus stop?"] { assert!(!only_stop(s), "{s}"); }
    }

    /// Scores of real calls on the robot, and of a quiet room.
    #[test]
    fn hears_people_call() {
        let any = |x: &[f32]| (0..x.len()).any(|i| name_called(x[i], if i > 0 { x[i - 1] } else { 0. }, if i > 1 { x[i - 2] } else { 0. }, 0.4));
        for x in [&[0.31, 0.71, 0.13][..], &[0.87, 0.13], &[0.59, 0.11], &[0.37, 0.49, 0.34], &[0.58, 0.58], &[0.73, 0.82, 0.18]] { assert!(any(x), "{x:?}"); }
        for x in [&[0.34, 0.24, 0.16][..], &[0.19, 0.17], &[0.33], &[0.41, 0.28, 0.1], &[0.42]] { assert!(!any(x), "{x:?}"); }
        assert!(!name_called(0.8, 0.3, 0.1, 0.) && name_called(0.8, 0.7, 0.1, 0.), "noise without a voice");
    }

    #[test]
    fn the_name_alone_is_no_question() {
        for s in ["Hey Hermes.", "Hermes?", "", "..."] { assert!(only_name(s), "{s}"); }
        for s in ["Hey Hermes, sit.", "What?"] { assert!(!only_name(s), "{s}"); }
    }

    #[test]
    fn hears_the_end_of_speech() {
        let mut t = Take::new(&VecDeque::new(), 0.7, 6.);
        for i in 0..400 {
            if let Heard::Done(sound) = t.add(&[0.; PIECE], (50..150).contains(&i)) {
                assert_eq!(i, 190);
                assert!((2.8..3.6).contains(&(sound.len() as f32 / RATE as f32)));
                return;
            }
        }
        panic!("no end");
    }

    #[test]
    fn silence_ends_the_wait() {
        let mut t = Take::new(&VecDeque::new(), 0.7, 1.);
        for i in 0..60 { if let Heard::Nothing = t.add(&[0.; PIECE], false) { assert_eq!(i, 50); return; } }
        panic!("waits for ever");
    }

    #[test]
    fn louder_never_overflows() {
        let mut b: Vec<u8> = [1000i16, -1000, 30000, -32768].iter().flat_map(|v| v.to_le_bytes()).collect();
        louder(&mut b, 2.);
        let v: Vec<i16> = b.chunks_exact(2).map(|b| i16::from_le_bytes([b[0], b[1]])).collect();
        assert!((v[0] - 2000).abs() < 2 && (v[1] + 2000).abs() < 2 && v[2] > 31000 && v[3] < -31000, "{v:?}");
    }

    #[test]
    fn wav_is_loud_and_complete() {
        let b = wav(&[0.1, -0.1, 0.05]);
        assert_eq!((b.len(), &b[..4], &b[36..40]), (50, &b"RIFF"[..], &b"data"[..]));
        assert_eq!(i16::from_le_bytes([b[44], b[45]]), 22937);
    }
}
