//! Sound for go1-voice: one TCP connection. Out: the microphone, 16-bit mono 16 kHz. In: speech to play, in frames
//! of a 32-bit length and 16-bit mono 24 kHz samples. Length 0: the speech is complete. LENGTH_CUT: be quiet now.
//! Both run in steps of 20 ms with short buffers: in a live conversation the speaker must follow at once.
//! Nothing listens to the microphone while nobody is connected.

use std::io::{Read, Write};
use std::net::{IpAddr, TcpListener, TcpStream};
use std::process::{Child, Command, Stdio};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const LENGTH_CUT: u32 = u32::MAX;
const LONGEST: u32 = 1 << 20;

/// The player of the speech. A warning tone takes the speaker from it.
pub type Speech = Arc<Mutex<Option<Child>>>;

pub fn quiet(s: &Speech) {
    if let Some(mut c) = s.lock().unwrap().take() { let _ = c.kill(); let _ = c.wait(); }
}

fn hear(device: &str, mut to: TcpStream) -> std::io::Result<Child> {
    let mut mic = Command::new("arecord").args(["-q", "-D", device, "--buffer-time=200000", "--period-time=20000", "-t", "raw", "-f", "S16_LE", "-r", "16000", "-c", "1"]).stdout(Stdio::piped()).spawn()?;
    let mut from = mic.stdout.take().unwrap();
    std::thread::spawn(move || {
        let mut b = [0u8; 640]; // 20 ms
        while from.read_exact(&mut b).is_ok() && to.write_all(&b).is_ok() {}
        let _ = to.shutdown(std::net::Shutdown::Both);
    });
    Ok(mic)
}

fn say(device: &str, from: &mut TcpStream, speech: &Speech) -> std::io::Result<()> {
    let (mut pipe, mut began) = (None, Instant::now());
    loop {
        let mut n = [0u8; 4];
        from.read_exact(&mut n)?;
        match u32::from_le_bytes(n) {
            LENGTH_CUT => { pipe = None; quiet(speech); }
            0 => pipe = None, // aplay plays the rest and ends
            n if n > LONGEST => return Err(std::io::ErrorKind::InvalidData.into()),
            n => {
                let mut b = vec![0u8; n as usize];
                from.read_exact(&mut b)?;
                // The player ends when something else holds the speaker, or when a tone takes it. Start it again: without this
                // the robot would stay silent for the rest of a conversation.
                if pipe.is_some() && began.elapsed() > Duration::from_millis(100) {
                    let over = speech.lock().unwrap().as_mut().map_or(Some("a tone took the speaker".to_string()), |c| c.try_wait().ok().flatten().map(|e| e.to_string()));
                    if let Some(why) = over { eprintln!("go1-face: player ended: {why}"); pipe = None; }
                }
                if pipe.is_none() {
                    began = Instant::now();
                    if let Some(mut old) = speech.lock().unwrap().take() { let _ = old.wait(); }
                    let mut c = Command::new("aplay").args(["-q", "-D", device, "--buffer-time=120000", "--period-time=20000", "-t", "raw", "-f", "S16_LE", "-r", "24000", "-c", "1"]).stdin(Stdio::piped()).spawn()?;
                    pipe = c.stdin.take();
                    *speech.lock().unwrap() = Some(c);
                }
                // A player that has just ended loses this piece, not the connection.
                if let Some(p) = &mut pipe { let _ = p.write_all(&b); }
            }
        }
    }
}

/// `peer`: the only computer that may listen to the microphone.
pub fn serve(listen: String, peer: IpAddr, device: String, speech: Speech) {
    let server = TcpListener::bind(&listen).expect("GO1_FACE_AUDIO");
    for c in server.incoming().flatten() {
        if c.peer_addr().map_or(true, |a| a.ip() != peer) { continue; }
        let _ = c.set_nodelay(true);
        let Ok(out) = c.try_clone() else { continue };
        match hear(&device, out) {
            Ok(mut mic) => {
                let mut c = c;
                let _ = say(&device, &mut c, &speech);
                let _ = mic.kill();
                let _ = mic.wait();
                quiet(&speech);
            }
            Err(e) => eprintln!("go1-face: arecord: {e}"),
        }
    }
}
