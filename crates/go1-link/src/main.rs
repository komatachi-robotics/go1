//! go1-link: operator orders over every path at once. See the library for the packets.
//!
//!   go1-link key <file>                                    make a new secret key; copy it to both sides
//!   go1-link robot <key file> <path>...                    on the robot, next to go1d (GO1_API, default 127.0.0.1:8000)
//!   go1-link operator <key file> <path>... -- <order>      send one order until the robot confirms it
//!   go1-link operator <key file> <path>... -- watch        show the robot's reports, and tell it that you are there
//!
//! Path:   udp:<host>:<port>      the robot listens there, the operator sends there
//!         serial:<device>[:<baud>]   a serial radio such as LoRa or a frequency-hopping modem (default 57600)
//! Order:  stop | stand | lie-down | return | goto <x> <y> [speed] [silence seconds]
//!
//! Silence: if the robot hears nothing for that long while it goes to the point or waits there, it comes back.
//! 0 (default): it finishes the mission and waits. The mission itself never needs the link.

use go1_link::{serial, Link, Message, Silence, OPERATOR, ROBOT};
use serde_json::{json, Value};
use std::fs::File;
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream, UdpSocket};
use std::sync::mpsc::{channel, Receiver, Sender};
use std::time::{Duration, Instant};

const REPEAT: Duration = Duration::from_millis(200);
const REPORT: Duration = Duration::from_millis(1000);
const PHASES: [&str; 8] = ["passive", "standing_up", "standing", "walking", "lying_down", "stopped", "jumping", "getting_up"];
const MISSIONS: [&str; 8] = ["none", "going", "returning", "arrived", "stuck", "cancelled", "stopped", "refused"];

fn fail(m: &str) -> ! { eprintln!("go1-link: {m}"); std::process::exit(1) }

enum Path { Udp { sock: UdpSocket, to: Option<SocketAddr> }, Serial(File) }

impl Path {
    /// Opens a path. Received bytes go to `rx` with the path number and the sender's address.
    fn open(spec: &str, robot: bool, id: usize, rx: Sender<(usize, Option<SocketAddr>, Vec<u8>)>) -> Path {
        let die = |e: std::io::Error| -> ! { fail(&format!("{spec}: {e}")) };
        if let Some(addr) = spec.strip_prefix("udp:") {
            let to: SocketAddr = addr.parse().unwrap_or_else(|_| fail(&format!("{spec}: use udp:<address>:<port>")));
            let sock = UdpSocket::bind(if robot { to } else { "0.0.0.0:0".parse().unwrap() }).unwrap_or_else(|e| die(e));
            let ear = sock.try_clone().unwrap_or_else(|e| die(e));
            std::thread::spawn(move || {
                let mut b = [0u8; 256];
                loop {
                    // An error here is a closed port on the other side. The path may come back.
                    match ear.recv_from(&mut b) {
                        Ok((n, from)) => if rx.send((id, Some(from), b[..n].to_vec())).is_err() { return },
                        Err(_) => std::thread::sleep(Duration::from_millis(50)),
                    }
                }
            });
            return Path::Udp { sock, to: (!robot).then_some(to) };
        }
        let Some(dev) = spec.strip_prefix("serial:") else { fail(&format!("{spec}: a path starts with udp: or serial:")) };
        let (dev, baud) = dev.rsplit_once(':').unwrap_or((dev, "57600"));
        let flag = if cfg!(target_os = "macos") { "-f" } else { "-F" };
        let set = std::process::Command::new("stty").args([flag, dev, baud, "raw", "-echo", "clocal"]).status();
        if !set.is_ok_and(|s| s.success()) { fail(&format!("{spec}: cannot set the serial port")); }
        let file = File::options().read(true).write(true).open(dev).unwrap_or_else(|e| die(e));
        let mut ear = file.try_clone().unwrap_or_else(|e| die(e));
        std::thread::spawn(move || {
            let mut b = [0u8; 256];
            loop {
                match ear.read(&mut b) {
                    Ok(n) if n > 0 => if rx.send((id, None, b[..n].to_vec())).is_err() { return },
                    _ => std::thread::sleep(Duration::from_millis(50)),
                }
            }
        });
        Path::Serial(file)
    }

    /// A path that fails must not stop the others.
    fn send(&mut self, packet: &[u8]) {
        match self {
            Path::Udp { sock, to: Some(to) } => { let _ = sock.send_to(packet, *to); }
            Path::Udp { to: None, .. } => {}
            Path::Serial(f) => { let _ = f.write_all(&serial::frame(packet)); }
        }
    }
}

struct Radio { link: Link, paths: Vec<Path>, readers: Vec<serial::Reader>, rx: Receiver<(usize, Option<SocketAddr>, Vec<u8>)> }

impl Radio {
    fn new(link: Link, specs: &[String], robot: bool) -> Radio {
        if specs.is_empty() { fail("no path given"); }
        let (tx, rx) = channel();
        let paths = specs.iter().enumerate().map(|(i, s)| Path::open(s, robot, i, tx.clone())).collect();
        Radio { link, paths, readers: specs.iter().map(|_| Default::default()).collect(), rx }
    }
    fn send(&mut self, packet: &[u8]) { for p in &mut self.paths { p.send(packet); } }

    /// The next good message within `wait`. The robot answers where the operator was heard last.
    fn hear(&mut self, wait: Duration) -> Option<(u64, Message)> {
        let end = Instant::now() + wait;
        loop {
            let (id, from, bytes) = self.rx.recv_timeout(end.saturating_duration_since(Instant::now())).ok()?;
            let mut got = None;
            match &mut self.paths[id] {
                Path::Udp { to, .. } => {
                    got = self.link.open(&bytes);
                    if got.is_some() && from.is_some() { *to = from; }
                }
                Path::Serial(_) => {
                    let link = &mut self.link;
                    self.readers[id].push(&bytes, |p| { let m = link.open(p); let ok = m.is_some(); if ok { got = m; } ok });
                }
            }
            if got.is_some() { return got; }
        }
    }
}

fn http(api: &str, method: &str, path: &str, body: &Value) -> Option<(u16, Value)> {
    let mut s = TcpStream::connect_timeout(&api.parse().ok()?, Duration::from_millis(500)).ok()?;
    s.set_read_timeout(Some(Duration::from_secs(1))).ok()?;
    let body = body.to_string();
    write!(s, "{method} {path} HTTP/1.0\r\nHost: {api}\r\nContent-Length: {}\r\n\r\n{body}", body.len()).ok()?;
    let mut b = String::new();
    s.read_to_string(&mut b).ok()?;
    let (head, body) = b.split_once("\r\n\r\n")?;
    Some((head.split(' ').nth(1)?.parse().ok()?, serde_json::from_str(body).ok()?))
}

fn robot(key: [u8; 32], key_file: &str, specs: &[String]) {
    let api = std::env::var("GO1_API").unwrap_or_else(|_| "127.0.0.1:8000".into());
    // Numbers already used, so that a recorded order stays dead after a restart.
    let memory = format!("{key_file}.heard");
    let last = std::fs::read_to_string(&memory).ok().and_then(|s| s.trim().parse().ok()).unwrap_or(0);
    let mut link = Link::new(&key, ROBOT);
    link.forget_before(last);
    let mut radio = Radio::new(link, specs, true);
    let (mut done, mut refused, mut heard, mut report) = (0u64, false, Instant::now(), Instant::now());
    let (mut silence, mut ordered) = (0u16, None);
    loop {
        if let Some((n, m)) = radio.hear(Duration::from_millis(100)) {
            heard = Instant::now();
            if m.is_order() {
                // Remember first: an order must never run twice, even if the power fails here.
                if let Err(e) = std::fs::write(&memory, n.to_string()) { eprintln!("go1-link: cannot write {memory}: {e}"); }
                let answer = match m {
                    Message::Stop => http(&api, "POST", "/stop", &json!({})),
                    Message::Stand => http(&api, "POST", "/stand", &json!({})),
                    Message::LieDown => http(&api, "POST", "/lie_down", &json!({})),
                    Message::Return => http(&api, "POST", "/return", &json!({})),
                    Message::Goto { x, y, speed, .. } => http(&api, "POST", "/goto", &json!({ "x": x, "y": y, "speed": speed })),
                    _ => None,
                };
                refused = !answer.is_some_and(|(code, _)| code < 300);
                silence = match m { Message::Goto { silence, .. } if !refused => silence.seconds, _ => 0 };
                eprintln!("go1-link: order {n} {m:?} {}", if refused { "refused" } else { "taken" });
                (done, ordered) = (n, Some(Instant::now()));
                report = Instant::now();
            }
        }
        if Instant::now() < report { continue; }
        // Often after an order: the confirmation must get through too.
        report = Instant::now() + if ordered.is_some_and(|t: Instant| t.elapsed() < Duration::from_secs(20)) { REPEAT } else { REPORT };
        let state = http(&api, "GET", "/state", &json!({})).map_or(json!({}), |s| s.1);
        let mission = state["mission"]["state"].as_str().unwrap_or("none");
        if silence > 0 && heard.elapsed() > Duration::from_secs(silence.into()) && matches!(mission, "going" | "arrived" | "stuck") {
            eprintln!("go1-link: silent for {silence} s: coming back");
            if http(&api, "POST", "/return", &json!({})).is_some_and(|(code, _)| code < 300) { silence = 0; }
        }
        let find = |list: &[&str], name: &str| list.iter().position(|m| *m == name).unwrap_or(0) as u8;
        let at = |k: &str| state["pose"][k].as_f64().unwrap_or(0.0) as f32;
        let status = Message::Status {
            done, phase: find(&PHASES, state["phase"].as_str().unwrap_or("passive")), mission: if refused { 7 } else { find(&MISSIONS, mission) },
            battery: state["battery"]["percent"].as_u64().unwrap_or(0) as u8, fault: state["core_fault"].as_u64().unwrap_or(0) as u8, x: at("x"), y: at("y"),
        };
        let packet = radio.link.seal(&status).1;
        radio.send(&packet);
    }
}

fn show(m: &Message) {
    if let Message::Status { phase, mission, battery, fault, x, y, .. } = m {
        let name = |l: &[&'static str], i: u8| l.get(i as usize).copied().unwrap_or("?");
        println!("{} | mission {} | at {x:.1}, {y:.1} m | battery {battery} %{}", name(&PHASES, *phase), name(&MISSIONS, *mission),
                 if *fault > 0 { format!(" | fault {fault}") } else { String::new() });
    }
}

fn operator(key: [u8; 32], specs: &[String], order: &[String]) {
    let mut radio = Radio::new(Link::new(&key, OPERATOR), specs, false);
    let words: Vec<&str> = order.iter().map(String::as_str).collect();
    let n = |s: &str| s.parse::<f32>().ok().filter(|v| v.is_finite()).unwrap_or_else(|| fail(&format!("not a number: {s}")));
    let m = match words[..] {
        ["watch"] => loop {
            let packet = radio.link.seal(&Message::Hello).1;
            radio.send(&packet);
            match radio.hear(REPORT) { Some((_, m)) => { show(&m); std::thread::sleep(REPORT / 2); } None => println!("nothing heard") }
        },
        ["stop"] => Message::Stop,
        ["stand"] => Message::Stand,
        ["lie-down"] => Message::LieDown,
        ["return"] => Message::Return,
        ["goto", x, y, ref rest @ ..] if rest.len() <= 2 => Message::Goto {
            x: n(x), y: n(y), speed: rest.first().map_or(0.5, |v| n(v)),
            silence: Silence { seconds: rest.get(1).map_or(0, |v| v.parse().unwrap_or_else(|_| fail("silence is a whole number of seconds"))) },
        },
        _ => fail("order: stop | stand | lie-down | return | goto <x> <y> [speed] [silence seconds] | watch"),
    };
    // The same packet again and again: the robot takes it once. No other packet in between, so it never gets old.
    let (number, packet) = radio.link.seal(&m);
    let limit = Instant::now() + Duration::from_secs(std::env::var("GO1_LINK_SECS").ok().and_then(|v| v.parse().ok()).unwrap_or(120));
    let mut sent = 0;
    while Instant::now() < limit {
        radio.send(&packet);
        sent += 1;
        let next = Instant::now() + REPEAT;
        while let Some((_, m)) = radio.hear(next.saturating_duration_since(Instant::now())) {
            if let Message::Status { done, mission, .. } = m {
                if done == number {
                    show(&m);
                    println!("confirmed after {sent} packets");
                    std::process::exit(i32::from(mission == 7));
                }
            }
        }
    }
    fail("no confirmation. The robot may have the order: its answer can be lost too")
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let usage = "usage: go1-link key <file> | robot <key file> <path>... | operator <key file> <path>... -- <order>";
    let [what, file, rest @ ..] = &args[..] else { fail(usage) };
    if what == "key" {
        use std::os::unix::fs::OpenOptionsExt;
        let mut key = [0u8; 32];
        File::open("/dev/urandom").and_then(|mut f| f.read_exact(&mut key)).unwrap_or_else(|e| fail(&e.to_string()));
        // Never overwrite a key: the other side would become deaf.
        File::options().write(true).create_new(true).mode(0o600).open(file).and_then(|mut f| f.write_all(&key)).unwrap_or_else(|e| fail(&format!("{file}: {e}")));
        return;
    }
    let key: [u8; 32] = std::fs::read(file).unwrap_or_else(|e| fail(&format!("{file}: {e}"))).try_into().unwrap_or_else(|_| fail("the key file must have 32 bytes"));
    match what.as_str() {
        "robot" => robot(key, file, rest),
        "operator" => {
            let cut = rest.iter().position(|a| a == "--").unwrap_or_else(|| fail(usage));
            operator(key, &rest[..cut], &rest[cut + 1..])
        }
        _ => fail(usage),
    }
}
