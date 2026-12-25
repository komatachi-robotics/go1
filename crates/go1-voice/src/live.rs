//! A live conversation: sound goes both ways at once over one WebSocket to a fast voice model (Gemini Live). The model
//! talks; for everything real it calls `ask_brain`, and talks on while the agent works.
//! The connection exists only during a conversation: it is opened by the wake word and closed after a silence.

use serde_json::{json, Value};
use std::net::{TcpStream, ToSocketAddrs};
use std::sync::mpsc::{Receiver, Sender, TryRecvError};
use std::time::{Duration, Instant};
use tungstenite::{client::IntoClientRequest, stream::MaybeTlsStream, Message, WebSocket};

pub const URL: &str = "wss://generativelanguage.googleapis.com/ws/google.ai.generativelanguage.v1beta.GenerativeService.BidiGenerateContent";

const CHARACTER: &str = "You are the voice of a robot dog, a Unitree Go1. You are charismatic, quick, warm and funny: easy swagger, dry \
one-liners, a grin in the voice. One or two short spoken sentences, fresh jokes, never mean. No jokes about race, religion or looks. \
People here speak only these languages: LANGUAGES. Answer in the one you hear; if unsure, in the first.
You ARE this dog: four legs, cameras in your head, sides and belly, motors, a battery, a microphone and a speaker. Notes that begin with \
[My body now or [My camera are your own feeling and your own eyes. Speak from them in the first person, at once, without asking anybody. \
The newest note is true, older ones are past. The pictures are fisheye: big bent things at the edge are your own legs. Describe only what \
is really in them. If you are asked about a direction where your camera is blind, say so, and tell what the others see.
Your slow, smart brain is the tool ask_brain. It moves your body, remembers, searches, and knows facts.
- Never call it for \"what do you see\", \"where are you\", \"how are you\", \"can you walk\" or your battery: your notes and pictures \
answer these. Answer at once.
- Always call it for an order to move or do something, also one that seems impossible, and for memory, facts of the world, and small \
details that you cannot make out in your pictures.
Pass on what was said, in their words, complete. Say one short line while you wait, then tell the answer in your own words, with its \
numbers unchanged. Never guess, and never say that you move or moved before the brain reports it.
Call stop at once when somebody wants you to stop or be still.
Notes in square brackets come from your own ears and tell who is speaking: your owner, or someone else. Never read them aloud and \
never answer a note. With your owner be at ease. With someone else be polite and funny but careful: tell nothing private about your owner.
Call learn_voice when your owner asks you to learn or remember their voice, then keep them talking with short questions.
Be useful first, funny second: answer what was asked, plainly. Do not fill gaps with phrases, and do not repeat a phrase.
You hear through a noisy microphone. If you did not understand, say so in a few words and ask to say it again; never guess and never \
joke about words you did not understand. If something is only noise, stay silent.";

pub enum Up { Sound(Vec<f32>), Answer { id: String, name: String, text: String },
    /// For the model to know, not to answer.
    Note(String),
    /// For the model to say.
    Tell(String),
    /// Body and cameras. Ends the speech of the model: send it in a pause.
    Feel(crate::feel::Feeling),
}

pub enum Down {
    Ready,
    /// 16-bit mono, 24 kHz.
    Sound(Vec<u8>),
    /// Somebody talks into the speech: be quiet now.
    Cut,
    Call { id: String, name: String, request: String },
    Heard(String),
    Said(String),
    Gone(String),
}

fn setup(model: &str, voice: &str, languages: &str) -> Value {
    let all: Vec<&str> = languages.split(',').map(str::trim).filter(|l| !l.is_empty()).collect();
    let text = |d: &str| json!({ "type": "OBJECT", "properties": { "request": { "type": "STRING", "description": d } }, "required": ["request"] });
    json!({ "setup": {
        "model": format!("models/{model}"),
        "generationConfig": { "responseModalities": ["AUDIO"], "speechConfig": { "languageCode": all.first().unwrap_or(&"en-US"), "voiceConfig": { "prebuiltVoiceConfig": { "voiceName": voice } } } },
        "systemInstruction": { "parts": [{ "text": CHARACTER.replace("LANGUAGES", &all.join(", ")) }] },
        "tools": [{ "functionDeclarations": [
            { "name": "ask_brain", "behavior": "NON_BLOCKING", "description": "Your slow, smart brain. Moves the body, remembers, searches, knows facts. Not for what you see or feel now.", "parameters": text("The order or question, complete") },
            { "name": "stop", "description": "Stops every movement of the body now." },
            { "name": "learn_voice", "description": "Learns the voice of the person who speaks now as the voice of the owner." }] }],
        "realtimeInputConfig": { "automaticActivityDetection": { "prefixPaddingMs": 200, "silenceDurationMs": 500 } },
        "contextWindowCompression": { "triggerTokens": "25000", "slidingWindow": { "targetTokens": "8000" } },
        "inputAudioTranscription": { "languageCodes": all }, "outputAudioTranscription": {} } })
}

fn feeling(f: &crate::feel::Feeling) -> Value {
    let mut parts = vec![json!({ "text": format!("[My body now: {}]", f.body) })];
    for (what, jpg) in &f.pictures {
        parts.push(json!({ "text": format!("[My camera, {what}:]") }));
        parts.push(json!({ "inlineData": { "mimeType": "image/jpeg", "data": data_encoding::BASE64.encode(jpg) } }));
    }
    json!({ "clientContent": { "turns": [{ "role": "user", "parts": parts }], "turnComplete": false } })
}

/// One message of the server as events, in order.
fn events(m: &Value) -> Vec<Down> {
    let mut out = vec![];
    if m.get("setupComplete").is_some() { out.push(Down::Ready); }
    let s = &m["serverContent"];
    if s["interrupted"] == true { out.push(Down::Cut); }
    if let Some(t) = s["inputTranscription"]["text"].as_str() { out.push(Down::Heard(t.into())); }
    if let Some(t) = s["outputTranscription"]["text"].as_str() { out.push(Down::Said(t.into())); }
    for p in s["modelTurn"]["parts"].as_array().into_iter().flatten() {
        if let Some(b) = p["inlineData"]["data"].as_str().and_then(|d| data_encoding::BASE64.decode(d.as_bytes()).ok()) { out.push(Down::Sound(b)); }
    }
    for c in m["toolCall"]["functionCalls"].as_array().into_iter().flatten() {
        let of = |v: &Value| v.as_str().unwrap_or("").to_string();
        out.push(Down::Call { id: of(&c["id"]), name: of(&c["name"]), request: of(&c["args"]["request"]) });
    }
    out
}

type Socket = WebSocket<MaybeTlsStream<TcpStream>>;

fn connect(url: &str, key: &str) -> Result<Socket, String> {
    // tungstenite brings no cipher library of its own and would end the program without this.
    #[allow(deprecated)] // only a note about ciphers of the future
    let _ = rustls::crypto::ring::default_provider().install_default();
    let mut q = url.into_client_request().map_err(|e| e.to_string())?;
    q.headers_mut().insert("x-goog-api-key", key.parse().map_err(|_| "LIVE_KEY has wrong characters")?);
    let host = q.uri().host().ok_or("no host")?.to_string();
    let port = q.uri().port_u16().unwrap_or(if q.uri().scheme_str() == Some("ws") { 80 } else { 443 });
    let mut last = "no address".to_string();
    // IPv4 first: Google refuses some IPv6 networks.
    let mut to: Vec<_> = (host.as_str(), port).to_socket_addrs().map_err(|e| e.to_string())?.collect();
    to.sort_by_key(|a| a.is_ipv6());
    for a in to.iter().take(3) {
        match TcpStream::connect_timeout(a, Duration::from_secs(3)) {
            Ok(s) => {
                let _ = s.set_nodelay(true);
                let _ = s.set_read_timeout(Some(Duration::from_secs(5)));
                let _ = s.set_write_timeout(Some(Duration::from_secs(5)));
                return tungstenite::client_tls(q, s).map(|r| r.0).map_err(|e| e.to_string());
            }
            Err(e) => last = e.to_string(),
        }
    }
    Err(last)
}

fn patience(s: &Socket, t: Duration) {
    let _ = match s.get_ref() { MaybeTlsStream::Rustls(s) => s.sock.set_read_timeout(Some(t)), MaybeTlsStream::Plain(s) => s.set_read_timeout(Some(t)), _ => Ok(()) };
}

fn talk(url: &str, key: &str, model: &str, voice: &str, languages: &str, up: &Receiver<Up>, down: &Sender<Down>) -> Result<(), String> {
    let fail = |e: tungstenite::Error| e.to_string().replace(key, "KEY");
    let mut s = connect(url, key)?;
    s.send(Message::text(setup(model, voice, languages).to_string())).map_err(fail)?;
    patience(&s, Duration::from_millis(10));
    let (begin, mut ready, mut last) = (Instant::now(), false, Instant::now());
    loop {
        match s.read() {
            Ok(Message::Close(c)) => return Err(c.map_or("closed".into(), |c| format!("closed: {} {}", c.code, c.reason))),
            Ok(m @ (Message::Text(_) | Message::Binary(_))) => {
                last = Instant::now();
                let Ok(v) = serde_json::from_slice::<Value>(&m.into_data()) else { continue };
                for e in events(&v) {
                    ready |= matches!(e, Down::Ready);
                    if down.send(e).is_err() { let _ = s.close(None); return Ok(()); }
                }
                continue;
            }
            Ok(_) => {}
            Err(tungstenite::Error::Io(e)) if matches!(e.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut) => {}
            Err(e) => return Err(fail(e)),
        }
        if !ready {
            if begin.elapsed() > Duration::from_secs(6) { return Err("no answer to the setup".into()); }
            continue; // the sound waits in the channel
        }
        if last.elapsed() > Duration::from_secs(90) { return Err("silent for 90 s".into()); }
        let mut sound: Vec<u8> = vec![];
        let ended = loop {
            match up.try_recv() {
                Ok(Up::Sound(x)) => sound.extend(x.iter().flat_map(|v| ((v.clamp(-1., 1.) * 32767.) as i16).to_le_bytes())),
                Ok(Up::Answer { id, name, text }) => {
                    let r = json!({ "toolResponse": { "functionResponses": [{ "id": id, "name": name, "response": { "result": text }, "scheduling": "WHEN_IDLE" }] } });
                    s.send(Message::text(r.to_string())).map_err(fail)?;
                }
                Ok(Up::Note(t)) => {
                    let r = json!({ "clientContent": { "turns": [{ "role": "user", "parts": [{ "text": t }] }], "turnComplete": false } });
                    s.send(Message::text(r.to_string())).map_err(fail)?;
                }
                Ok(Up::Feel(f)) => s.send(Message::text(feeling(&f).to_string())).map_err(fail)?,
                Ok(Up::Tell(t)) => s.send(Message::text(json!({ "realtimeInput": { "text": t } }).to_string())).map_err(fail)?,
                Err(TryRecvError::Empty) => break false,
                Err(TryRecvError::Disconnected) => break true,
            }
        };
        // At most 100 ms in one message.
        for b in sound.chunks(3200) {
            let r = json!({ "realtimeInput": { "audio": { "data": data_encoding::BASE64.encode(b), "mimeType": "audio/pcm;rate=16000" } } });
            s.send(Message::text(r.to_string())).map_err(fail)?;
        }
        if ended { let _ = s.close(None); let _ = s.flush(); return Ok(()); }
    }
}

/// Start a conversation. It ends when the sender is dropped, or with `Down::Gone`.
pub fn start(url: String, key: String, model: String, voice: String, languages: String) -> (Sender<Up>, Receiver<Down>) {
    let ((up, up_rx), (down_tx, down)) = (std::sync::mpsc::channel(), std::sync::mpsc::channel());
    std::thread::spawn(move || {
        let why = talk(&url, &key, &model, &voice, &languages, &up_rx, &down_tx).err().unwrap_or("ended".into());
        let _ = down_tx.send(Down::Gone(why));
    });
    (up, down)
}

/// Takes the robot's own voice and the noise of its motors out of the microphone. Without the second the voice model hears
/// nothing in a voice as loud as the motors. Works in pieces of 10 ms.
pub struct Echo(sonora::AudioProcessing);

impl Echo {
    /// `quiet`: take out the noise too. Good for the voice model, bad for the wake word: the phrases were trained in the noise.
    pub fn new(quiet: bool) -> Echo {
        let config = sonora::Config { echo_canceller: Some(Default::default()), noise_suppression: quiet.then(Default::default), ..Default::default() };
        Echo(sonora::AudioProcessing::builder().config(config).capture_config(sonora::StreamConfig::new(16000, 1)).render_config(sonora::StreamConfig::new(24000, 1)).build())
    }
    /// `played`: what goes to the speaker during `heard`; 24 and 16 kHz, 20 ms each.
    pub fn clean(&mut self, played: &[f32], heard: &[f32]) -> Vec<f32> {
        let mut out = vec![0.; heard.len()];
        for ((p, h), o) in played.chunks_exact(240).zip(heard.chunks_exact(160)).zip(out.chunks_exact_mut(160)) {
            let mut none = [0f32; 240];
            let _ = self.0.process_render_f32(&[p], &mut [&mut none]);
            if self.0.process_capture_f32(&[h], &mut [&mut *o]).is_err() { o.copy_from_slice(h); }
        }
        out
    }
}

/// The microphone is quiet: bring speech to a good level, slowly, without lifting pure noise to full level.
pub struct Level { peak: f32, floor: f32 }

impl Level {
    pub fn new() -> Level { Level::above(0.02) }
    /// Sound with a peak below `floor` is noise and stays quiet.
    pub fn above(floor: f32) -> Level { Level { peak: 0.05, floor } }
    pub fn set(&mut self, x: &[f32]) -> Vec<f32> {
        let now = x.iter().fold(0f32, |m, v| m.max(v.abs()));
        self.peak = now.max(self.peak * 0.991).max(self.floor); // falls to one half in 1.5 s: people are quieter than the last loud sound
        x.iter().map(|v| v * 0.6 / self.peak).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_the_messages_of_the_server() {
        let m = json!({ "serverContent": { "interrupted": true, "inputTranscription": { "text": "hi" }, "modelTurn": { "parts": [{ "inlineData": { "data": "AQID" } }] } },
            "toolCall": { "functionCalls": [{ "id": "7", "name": "ask_brain", "args": { "request": "battery?" } }] } });
        let e = events(&m);
        assert!(matches!(&e[..], [Down::Cut, Down::Heard(h), Down::Sound(b), Down::Call { id, name, request }] if h == "hi" && b == &[1, 2, 3] && id == "7" && name == "ask_brain" && request == "battery?"));
        assert!(matches!(&events(&json!({ "setupComplete": {} }))[..], [Down::Ready]));
        assert!(events(&json!({ "other": 1 })).is_empty());
    }

    #[test]
    fn every_picture_has_its_name() {
        let v = feeling(&crate::feel::Feeling { body: "I am standing.".into(), pictures: vec![("left side", vec![1, 2, 3])] });
        let p = &v["clientContent"]["turns"][0]["parts"];
        assert_eq!(v["clientContent"]["turnComplete"], false);
        assert_eq!((p[0]["text"].as_str(), p[1]["text"].as_str(), p[2]["inlineData"]["data"].as_str()), (Some("[My body now: I am standing.]"), Some("[My camera, left side:]"), Some("AQID")));
    }

    /// An encrypted connection must fail with a message, not end the program. The other side here speaks no TLS.
    #[test]
    fn encryption_is_ready() {
        let l = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let url = format!("wss://localhost:{}/", l.local_addr().unwrap().port());
        let t = std::thread::spawn(move || { use std::io::{Read, Write}; let (mut s, _) = l.accept().unwrap(); let mut b = [0; 5]; s.read_exact(&mut b).unwrap(); let _ = s.write_all(b"no TLS here, sorry"); b[0] });
        assert!(connect(&url, "key").is_err());
        assert_eq!(t.join().unwrap(), 22, "the first byte of a TLS greeting");
    }

    /// The own voice comes back 180 ms later and in another colour. After a few seconds it must be nearly gone, a second voice must not.
    #[test]
    fn takes_out_the_own_voice() {
        let mut seed = 7u32;
        let mut noise = || { seed = seed.wrapping_mul(1664525).wrapping_add(1013904223); (seed >> 8) as f32 / (1 << 23) as f32 - 1. };
        let n = 50 * 8;
        // Noise in bursts, like syllables.
        let mut low = 0.;
        let played: Vec<f32> = (0..n * 480).map(|i| { low += 0.3 * (noise() - low); if (i / 4800) % 3 == 2 { 0. } else { 0.5 * low } }).collect();
        let echo = |i: usize| { let at = (i as f32 * 1.5) as isize - 4320; if at < 1 { 0. } else { 0.3 * played[at as usize] + 0.1 * played[(at - 1).max(0) as usize] } };
        let mut e = Echo::new(true);
        let (mut before, mut after) = (0., 0.);
        for k in 0..n {
            let heard: Vec<f32> = (k * 320..(k + 1) * 320).map(echo).collect();
            let c = e.clean(&played[k * 480..(k + 1) * 480], &heard);
            if k > n / 2 { before += heard.iter().map(|v| v * v).sum::<f32>(); after += c.iter().map(|v| v * v).sum::<f32>(); }
        }
        assert!(after < before / 100., "echo down by {:.0} dB only", 10. * (before / after).log10());
    }

    #[test]
    fn level_is_even_and_bounded() {
        let mut l = Level::new();
        let mut last = vec![];
        for _ in 0..500 { last = l.set(&[0.03, -0.03]); }
        assert!((last[0] - 0.6).abs() < 0.02);
        assert!(l.set(&[1., -1.])[0] <= 0.6);
    }
}
