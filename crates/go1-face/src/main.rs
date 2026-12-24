//! go1-face: the twelve face lights and the speaker. Replaces Unitree's faceLightServer, faceLightMqtt and wsaudio.
//!
//! Runs on the camera computer in the head (192.168.123.13). One text command per UDP packet:
//!
//!   state <phase> <battery %>    from go1d, several times per second: the lights show it, tones warn
//!   light auto | off | <rrggbb> | <rrggbb>,... (12)    auto shows the state again
//!   sound ready | warn | fault | low | horn
//!   volume <0-100>
//!
//! A fault or an empty battery is shown even if `light` set another colour.
//!
//! Lights: chips of the WS2812 kind on SPI, 3.2 MHz, four SPI bits per light bit, red first.
//! Sound for go1-voice goes over TCP, see audio.rs: GO1_FACE_AUDIO (address, off if unset), GO1_FACE_AUDIO_PEER (192.168.123.161).
//! Environment: GO1_FACE_LISTEN (0.0.0.0:8017), GO1_FACE_SPI (/dev/spidev0.0), GO1_FACE_SOUND (plughw:CARD=Device).

mod audio;

use std::io::Write;
use std::net::UdpSocket;
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant};

const LEDS: usize = 12;
type Rgb = [u8; 3];
const LOW_BATTERY: u8 = 20;

/// Two light bits per byte: 0 is a short pulse (1000), 1 a long one (1110). The last byte keeps the line low.
fn encode(leds: &[Rgb; LEDS]) -> [u8; LEDS * 12 + 1] {
    let mut out = [0u8; LEDS * 12 + 1];
    for (i, v) in leds.iter().flatten().enumerate() {
        for k in 0..4 {
            out[i * 4 + k] = [0x88, 0x8e, 0xe8, 0xee][(v >> (6 - 2 * k) & 3) as usize];
        }
    }
    out
}

fn scale(c: Rgb, k: f32) -> Rgb { c.map(|v| (v as f32 * k.clamp(0., 1.)) as u8) }

fn colour(s: &str) -> Option<Rgb> {
    let s = s.strip_prefix('#').unwrap_or(s);
    if s.len() != 6 || !s.bytes().all(|b| b.is_ascii_hexdigit()) { return None; }
    let b = |i: usize| u8::from_str_radix(&s[i..i + 2], 16).ok();
    Some([b(0)?, b(2)?, b(4)?])
}

#[derive(Clone, Debug, PartialEq)]
enum Lights { Auto, Fixed([Rgb; LEDS]) }

#[derive(Clone, Copy, Debug, PartialEq)]
enum Sound { Ready, Warn, Fault, Low, Horn }

impl Sound {
    fn from_name(s: &str) -> Option<Sound> {
        Some(match s { "ready" => Sound::Ready, "warn" => Sound::Warn, "fault" => Sound::Fault, "low" => Sound::Low, "horn" => Sound::Horn, _ => return None })
    }
    /// Tones: Hz (0 is silence) and ms.
    fn tones(self) -> &'static [(f32, u32)] {
        match self {
            Sound::Ready => &[(660., 90), (880., 140)],
            Sound::Warn => &[(880., 120), (0., 80), (880., 120), (0., 80), (880., 120)],
            Sound::Fault => &[(740., 180), (520., 180), (370., 350)],
            Sound::Low => &[(440., 150), (0., 100), (440., 150)],
            Sound::Horn => &[(420., 600)],
        }
    }
    /// 16-bit mono, 48 kHz. 5 ms ramps: no clicks.
    fn samples(self, volume: f32) -> Vec<u8> {
        let mut out = Vec::new();
        for &(hz, ms) in self.tones() {
            let n = 48 * ms;
            for i in 0..n {
                let edge = (i.min(n - i) as f32 / 240.).min(1.);
                let t = i as f32 / 48000. * hz * std::f32::consts::TAU;
                let v = (t.sin() + 0.3 * (2. * t).sin()) / 1.3 * edge * volume;
                out.extend_from_slice(&((v * 32000.) as i16).to_le_bytes());
            }
        }
        out
    }
}

struct Face {
    phase: String,
    battery: u8,
    heard: Option<Instant>,
    lights: Lights,
    volume: f32,
    low_said: Option<Instant>,
}

impl Face {
    fn new() -> Face { Face { phase: String::new(), battery: 100, heard: None, lights: Lights::Auto, volume: 0.3, low_said: None } }

    /// Take one command. Returns the sound to play.
    fn command(&mut self, text: &str, now: Instant) -> Result<Option<Sound>, &'static str> {
        let words: Vec<&str> = text.split_whitespace().collect();
        match words[..] {
            ["state", phase, battery] => {
                let battery = battery.parse().ok().filter(|v| *v <= 100).ok_or("battery must be 0 to 100")?;
                let live = self.heard.is_some_and(|t| now - t < Duration::from_secs(3));
                let new = phase != self.phase;
                let mut sound = None;
                if new {
                    sound = match phase {
                        "standing_up" | "getting_up" => Some(Sound::Warn),
                        "stopped" => Some(Sound::Fault),
                        "standing" if live && matches!(&self.phase[..], "standing_up" | "getting_up") => Some(Sound::Ready),
                        _ => None,
                    };
                }
                // 0 comes before the first reading.
                if sound.is_none() && (1..LOW_BATTERY).contains(&battery) && self.low_said.map_or(true, |t| now - t > Duration::from_secs(60)) {
                    self.low_said = Some(now);
                    sound = Some(Sound::Low);
                }
                (self.phase, self.battery, self.heard) = (phase.to_string(), battery, Some(now));
                Ok(sound)
            }
            ["light", "auto"] => { self.lights = Lights::Auto; Ok(None) }
            ["light", "off"] => { self.lights = Lights::Fixed([[0; 3]; LEDS]); Ok(None) }
            ["light", list] => {
                let c: Vec<Rgb> = list.split(',').map(colour).collect::<Option<_>>().ok_or("a colour is rrggbb")?;
                self.lights = Lights::Fixed(if c.len() == 1 { [c[0]; LEDS] } else { c.try_into().map_err(|_| "give 1 or 12 colours")? });
                Ok(None)
            }
            ["sound", name] => Sound::from_name(name).map(Some).ok_or("sounds: ready warn fault low horn"),
            ["volume", v] => { self.volume = v.parse::<u8>().ok().filter(|v| *v <= 100).ok_or("volume must be 0 to 100")? as f32 / 100.; Ok(None) }
            _ => Err("commands: state light sound volume"),
        }
    }

    /// What the lights show. `t`: seconds, for the moving patterns.
    fn show(&self, t: f32, now: Instant) -> [Rgb; LEDS] {
        let wave = 0.5 - 0.5 * (t * std::f32::consts::TAU / 2.).cos(); // 2 s
        let blink = if t.fract() < 0.5 { 1. } else { 0. };
        let live = self.heard.is_some_and(|h| now - h < Duration::from_secs(3));
        if live && self.phase == "stopped" { return [scale([255, 0, 0], blink); LEDS]; }
        if live && (1..LOW_BATTERY).contains(&self.battery) && blink == 0. { return [[160, 60, 0]; LEDS]; }
        if let Lights::Fixed(c) = self.lights { return c; }
        if !live { return [scale([0, 0, 60], 0.15 + 0.85 * wave); LEDS]; } // on, but no controller runs
        match &self.phase[..] {
            // It moves soon, or moves on the spot: keep away.
            "standing_up" | "getting_up" | "lying_down" | "jumping" => {
                let on = (t * 8.) as usize % 3;
                std::array::from_fn(|i| if i % 3 == on { [255, 150, 0] } else { [30, 16, 0] })
            }
            "standing" => [[40, 160, 90]; LEDS],
            "walking" => [[255; 3]; LEDS], // also a head light for the cameras
            _ => [[24; 3]; LEDS],
        }
    }
}

struct Spi(std::fs::File);
impl Spi {
    fn open(path: &str) -> std::io::Result<Spi> {
        use std::os::fd::AsRawFd;
        let f = std::fs::OpenOptions::new().write(true).open(path)?;
        let (mode, bits, hz) = (3u8, 8u8, 3_200_000u32);
        // SPI_IOC_WR_MODE, _BITS_PER_WORD, _MAX_SPEED_HZ. `as _`: the request type differs between C libraries.
        let ok = unsafe {
            libc::ioctl(f.as_raw_fd(), 0x4001_6b01u32 as _, &mode) >= 0
                && libc::ioctl(f.as_raw_fd(), 0x4001_6b03u32 as _, &bits) >= 0
                && libc::ioctl(f.as_raw_fd(), 0x4004_6b04u32 as _, &hz) >= 0
        };
        if ok { Ok(Spi(f)) } else { Err(std::io::Error::last_os_error()) }
    }
}

fn play(device: &str, sound: Sound, volume: f32) -> Option<Child> {
    let mut p = Command::new("aplay").args(["-q", "-D", device, "-t", "raw", "-f", "S16_LE", "-r", "48000", "-c", "1"])
        .stdin(Stdio::piped()).spawn().map_err(|e| eprintln!("go1-face: aplay: {e}")).ok()?;
    let (mut pipe, data) = (p.stdin.take()?, sound.samples(volume));
    std::thread::spawn(move || { let _ = pipe.write_all(&data); });
    Some(p)
}

fn main() {
    let env = |k: &str, d: &str| std::env::var(k).unwrap_or_else(|_| d.to_string());
    let sock = UdpSocket::bind(env("GO1_FACE_LISTEN", "0.0.0.0:8017")).expect("GO1_FACE_LISTEN");
    let device = env("GO1_FACE_SOUND", "plughw:CARD=Device");
    let mut spi = Spi::open(&env("GO1_FACE_SPI", "/dev/spidev0.0")).expect("open the lights");
    sock.set_read_timeout(Some(Duration::from_millis(40))).unwrap();
    let (mut face, start) = (Face::new(), Instant::now());
    let mut playing: Option<Child> = None;
    let speech = audio::Speech::default();
    let listen = env("GO1_FACE_AUDIO", "");
    if !listen.is_empty() {
        let peer = env("GO1_FACE_AUDIO_PEER", "192.168.123.161").parse().expect("GO1_FACE_AUDIO_PEER");
        let (device, speech) = (device.clone(), speech.clone());
        std::thread::spawn(move || audio::serve(listen, peer, device, speech));
    }
    let mut last = None;
    let mut sent = start;
    let mut buf = [0u8; 256];
    loop {
        if let Ok((n, from)) = sock.recv_from(&mut buf) {
            match face.command(&String::from_utf8_lossy(&buf[..n]), Instant::now()) {
                // One at a time: a sound that comes during another one is dropped.
                Ok(Some(s)) if playing.as_mut().map_or(true, |p| !matches!(p.try_wait(), Ok(None))) => {
                    audio::quiet(&speech); // tones warn: they come before speech
                    playing = play(&device, s, face.volume);
                }
                Ok(_) => {}
                Err(e) => { let _ = sock.send_to(e.as_bytes(), from); }
            }
        }
        // Up to 50 pictures per second, only if something changed; once per second anyway.
        let now = Instant::now();
        if now - sent < Duration::from_millis(20) { continue; }
        let leds = face.show((now - start).as_secs_f32(), now);
        if last != Some(leds) || now - sent > Duration::from_secs(1) {
            if let Err(e) = spi.0.write_all(&encode(&leds)) { panic!("lights: {e}"); }
            (last, sent) = (Some(leds), now);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encoding() {
        let mut leds = [[0u8; 3]; LEDS];
        leds[0] = [0xff, 0x00, 0b00_01_10_11];
        let b = encode(&leds);
        assert_eq!(b.len(), 145);
        assert_eq!(b[..12], [0xee, 0xee, 0xee, 0xee, 0x88, 0x88, 0x88, 0x88, 0x88, 0x8e, 0xe8, 0xee]);
        assert!(b[12..144].iter().all(|v| *v == 0x88) && b[144] == 0);
    }

    #[test]
    fn warns_before_it_moves_once() {
        let (mut f, t) = (Face::new(), Instant::now());
        assert_eq!(f.command("state passive 80", t), Ok(None));
        assert_eq!(f.command("state standing_up 80", t), Ok(Some(Sound::Warn)));
        assert_eq!(f.command("state standing_up 80", t), Ok(None));
        assert_eq!(f.command("state standing 80", t), Ok(Some(Sound::Ready)));
        assert_eq!(f.command("state walking 80", t), Ok(None));
        assert_eq!(f.command("state standing 80", t), Ok(None));
        assert_eq!(f.command("state stopped 80", t), Ok(Some(Sound::Fault)));
    }

    #[test]
    fn low_battery_once_a_minute() {
        let (mut f, t) = (Face::new(), Instant::now());
        assert_eq!(f.command("state standing 0", t), Ok(None));
        assert_eq!(f.command("state standing 19", t), Ok(Some(Sound::Low)));
        assert_eq!(f.command("state standing 19", t + Duration::from_secs(30)), Ok(None));
        assert_eq!(f.command("state standing 19", t + Duration::from_secs(61)), Ok(Some(Sound::Low)));
    }

    #[test]
    fn a_fault_beats_a_set_colour_and_silence_shows_blue() {
        let (mut f, t) = (Face::new(), Instant::now());
        f.command("light 00ff00", t).unwrap();
        assert_eq!(f.show(0., t), [[0, 255, 0]; LEDS]);
        f.command("state stopped 80", t).unwrap();
        assert_eq!(f.show(0., t), [[255, 0, 0]; LEDS]);
        f.command("light auto", t).unwrap();
        let late = f.show(1., t + Duration::from_secs(4))[0];
        assert!(late[0] == 0 && late[1] == 0 && late[2] > 0);
    }

    #[test]
    fn bad_commands_change_nothing() {
        let (mut f, t) = (Face::new(), Instant::now());
        for c in ["", "light", "light red", "light ff00zz", "light ffffff,000000", "sound x", "volume 101", "state standing 300", "light \u{e9}\u{e9}\u{e9}"] {
            assert!(f.command(c, t).is_err(), "{c}");
        }
        assert_eq!(f.lights, Lights::Auto);
        assert!(f.command(&format!("light {}", ["010203"; 12].join(",")), t).is_ok());
    }

    #[test]
    fn sounds_are_short_and_not_clipped() {
        for s in [Sound::Ready, Sound::Warn, Sound::Fault, Sound::Low, Sound::Horn] {
            let b = s.samples(1.);
            assert!(b.len() < 96_000);
            assert!(b.chunks(2).all(|c| i16::from_le_bytes([c[0], c[1]]).abs() <= 32000));
        }
    }
}
