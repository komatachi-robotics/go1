//! go1-policy: run the learned walking policy through go1-core.
//!
//!   go1-policy bench
//!   go1-policy run [vx=0.3] [vy=0] [yaw=0] [gait=trot|pronk|pace|bound] [freq=3] [foot=0.08] [height=0] [secs=5]
//!
//! Sequence: stand up from the measured pose (3 s), hold (1 s), policy (secs), policy at zero speed (1 s),
//! back to the start pose (3 s). Any fault, stale state or tilt over 0.8 rad stops sending, and go1-core brakes.
//! Env: GO1_CORE (default 192.168.123.161:8010), GO1_POLICY (default models/wtw.bin),
//!      GO1_HEADING_HOLD (default 1: hold the commanded heading with the IMU; 0 = off).

use go1_policy::{gravity, load, yaw, MAX_YAW, Command, Controller, Gait, HeadingHold, Sensors, DEFAULT_Q, DT, KD, KP};
use go1_proto::core::{CoreState, JointTarget, Targets, SUBSCRIBE_MAGIC};
use std::net::UdpSocket;
use std::time::{Duration, Instant};

const MAX_VX: f32 = 2.0;
const MAX_VY: f32 = 0.6;
const MAX_SECS: f32 = 20.0;

fn controller() -> Controller {
    let path = std::env::var("GO1_POLICY").unwrap_or_else(|_| "models/wtw.bin".into());
    let bytes = std::fs::read(&path).unwrap_or_else(|e| fail(&format!("cannot read {path}: {e}")));
    let (a, b) = load(&bytes).unwrap_or_else(|e| fail(&format!("{path}: {e}")));
    Controller::new(a, b)
}

fn fail(m: &str) -> ! {
    eprintln!("go1-policy: {m}");
    std::process::exit(1)
}

fn bench() {
    let mut c = controller();
    let s = Sensors { quat: [1.0, 0.0, 0.0, 0.0], q: DEFAULT_Q, dq: [0.0; 12] };
    for _ in 0..50 { c.step(&s); }
    let mut t: Vec<f64> = (0..1000).map(|_| { let t0 = Instant::now(); std::hint::black_box(c.step(&s)); t0.elapsed().as_secs_f64() * 1e6 }).collect();
    t.sort_by(|a, b| a.partial_cmp(b).unwrap());
    println!("policy step: median {:.0} us, p99 {:.0} us, max {:.0} us (budget 20000 us at 50 Hz)", t[500], t[990], t[999]);
}

fn parse(args: &[String]) -> (Command, f32) {
    let mut c = Command { vx: 0.3, ..Command::default() };
    let mut secs = 5.0;
    for a in args {
        let (k, v) = a.split_once('=').unwrap_or_else(|| fail(&format!("option must be key=value: {a}")));
        if k == "gait" { c.gait = Gait::parse(v).unwrap_or_else(|| fail("gait must be trot, pronk, pace or bound")); continue; }
        let x: f32 = v.parse().ok().filter(|x: &f32| x.is_finite()).unwrap_or_else(|| fail(&format!("not a number: {a}")));
        let ok = match k {
            "vx" => { c.vx = x; x.abs() <= MAX_VX }
            "vy" => { c.vy = x; x.abs() <= MAX_VY }
            "yaw" => { c.yaw = x; x.abs() <= MAX_YAW }
            "freq" => { c.freq = x; (2.0..=4.0).contains(&x) }
            "foot" => { c.foot_swing = x; (0.03..=0.35).contains(&x) }
            "height" => { c.height = x; (-0.3..=0.3).contains(&x) }
            "secs" => { secs = x; x > 0.0 && x <= MAX_SECS }
            _ => fail(&format!("unknown option: {k}")),
        };
        if !ok { fail(&format!("{a} is outside the allowed range")); }
    }
    (c, secs)
}

fn run(args: &[String]) {
    let (cmd, secs) = parse(args);
    let mut ctl = controller();
    let core = std::env::var("GO1_CORE").unwrap_or_else(|_| "192.168.123.161:8010".into());
    let sock = UdpSocket::bind("0.0.0.0:0").expect("bind");
    sock.connect(&core).expect("connect");
    sock.set_read_timeout(Some(Duration::from_millis(200))).unwrap();
    let mut b = [0u8; 512];
    sock.send(&SUBSCRIBE_MAGIC).unwrap();
    let first = sock.recv(&mut b).ok().and_then(|n| CoreState::decode(&b[..n]));
    let Some(first) = first else { fail(&format!("no state from go1-core at {core}: not moving")) };
    if first.fault != 0 { fail(&format!("go1-core has fault {}: not moving", first.fault)); }
    sock.set_nonblocking(true).unwrap();
    println!("command {cmd:?}, {secs} s");

    let q0 = first.q;
    let (t_up, t_hold) = (3.0f32, 1.0f32);
    let t_walk = t_up + t_hold;
    let (t_settle, t_end) = (t_walk + secs, t_walk + secs + 1.0);
    let t_done = t_end + 3.0;
    let blend = |a: &[f32; 12], b: &[f32; 12], x: f32| { let s = x * x * (3.0 - 2.0 * x); std::array::from_fn(|i| a[i] + s * (b[i] - a[i])) };

    let mut last = first;
    let mut last_rx = Instant::now();
    let (mut seq, mut worst_us, mut max_tilt) = (0u32, 0f64, 0f32);
    let mut q_end = DEFAULT_Q;
    let t0 = Instant::now();
    let mut tick = 0u32;
    let mut stop = None;
    let mut hold = HeadingHold::default();
    let hold_on = std::env::var("GO1_HEADING_HOLD").map(|v| v != "0").unwrap_or(true);
    loop {
        let deadline = t0 + Duration::from_millis(20 * tick as u64);
        if let Some(d) = deadline.checked_duration_since(Instant::now()) { std::thread::sleep(d); }
        tick += 1;
        while let Ok(n) = sock.recv(&mut b) {
            if let Some(s) = CoreState::decode(&b[..n]) { last = s; last_rx = Instant::now(); }
        }
        let t = t0.elapsed().as_secs_f32();
        let g = gravity(last.quat);
        let tilt = (g[0] * g[0] + g[1] * g[1]).sqrt().asin();
        max_tilt = max_tilt.max(tilt);
        if last.fault != 0 { stop = Some(format!("go1-core fault {}", last.fault)); break; }
        if last_rx.elapsed() > Duration::from_millis(60) { stop = Some("state from go1-core is stale".into()); break; }
        if tilt > 0.8 { stop = Some(format!("tilt {tilt:.2} rad")); break; }
        if t >= t_done { break; }

        let started = Instant::now();
        let (q, kp, kd) = if t < t_up {
            (blend(&q0, &DEFAULT_Q, t / t_up), KP, KD)
        } else if t < t_walk {
            (DEFAULT_Q, KP, KD)
        } else if t < t_end {
            if t < t_walk + 0.03 { ctl.reset(); hold.reset(); }
            let mut c = if t < t_settle { cmd } else { Command { gait: Gait::Trot, ..Command::default() } };
            if hold_on { c.yaw = hold.yaw_command(c.yaw, yaw(last.quat), DT); }
            ctl.cmd = c;
            let q = ctl.step(&Sensors { quat: last.quat, q: last.q, dq: last.dq });
            q_end = last.q;
            (q, KP, KD)
        } else {
            (blend(&q_end, &q0, (t - t_end) / 3.0), KP, KD)
        };
        worst_us = worst_us.max(started.elapsed().as_secs_f64() * 1e6);
        seq += 1;
        let mut tg = Targets { seq, ..Default::default() };
        for i in 0..12 { tg.joints[i] = JointTarget { q: q[i], dq: 0.0, tau: 0.0, kp, kd }; }
        let _ = sock.send(&tg.encode());
    }
    println!("worst compute per step {worst_us:.0} us; max tilt {max_tilt:.2} rad; end mode {} fault {}", last.mode, last.fault);
    if let Some(why) = stop {
        fail(&format!("stopped at {:.1} s: {why}; go1-core brakes", t0.elapsed().as_secs_f32()));
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        Some("bench") => bench(),
        Some("run") => run(&args[1..]),
        _ => fail("usage: go1-policy bench | run [vx=] [vy=] [yaw=] [gait=trot|pronk|pace|bound] [freq=] [foot=] [height=] [secs=]"),
    }
}
