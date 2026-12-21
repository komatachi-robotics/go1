//! go1-policy: run the learned walking policy through go1-core.
//!
//!   go1-policy bench
//!   go1-policy serve        daemon for go1d: PolicyCmd packets in, PolicyStatus out (go1_proto::policy)
//!   go1-policy run [vx=0.3] [vy=0] [yaw=0] [gait=trot|pronk|pace|bound] [freq=3] [foot=0.08] [height=0] [secs=5]
//!
//! Sequence: stand up from the measured pose (3 s), hold (1 s), policy (secs), policy at zero speed (1 s),
//! back to the start pose (3 s). Any fault, stale state or tilt over 0.8 rad stops sending, and go1-core brakes.
//! Env: GO1_CORE (default 192.168.123.161:8010), GO1_POLICY (default models/wtw.bin),
//!      GO1_HEADING_HOLD (default 1: hold the commanded heading with the IMU; 0 = off),
//!      GO1_POLICY_LISTEN (serve; default 127.0.0.1:8011).

use go1_policy::{gravity, load, yaw, MAX_YAW, Command, Controller, Gait, HeadingHold, Sensors, DEFAULT_Q, DT, KD, KP};
use go1_proto::core::{CoreState, JointTarget, Targets, STOP_MAGIC, SUBSCRIBE_MAGIC};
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
    go1_proto::lockout::simulation(&[&core]);
    let sock = UdpSocket::bind("127.0.0.1:0").expect("bind");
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
        let tilt = (-g[2]).clamp(-1.0, 1.0).acos();
        max_tilt = max_tilt.max(tilt);
        if last.fault != 0 { stop = Some(format!("go1-core fault {}", last.fault)); break; }
        if last_rx.elapsed() > Duration::from_millis(60) { stop = Some("state from go1-core is stale".into()); break; }
        if !tilt.is_finite() || tilt > 0.8 { stop = Some(format!("tilt {tilt:.2} rad")); break; }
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
        let _ = sock.send(&STOP_MAGIC);
        fail(&format!("stopped at {:.1} s: {why}; go1-core brakes", t0.elapsed().as_secs_f32()));
    }
}

/// Lying pose, robot order: legs folded under the body (calf at go1-core's limit).
const LIE_Q: [f32; 12] = [-0.1, 1.2, -2.7, 0.1, 1.2, -2.7, -0.1, 1.2, -2.7, 0.1, 1.2, -2.7];
/// Loss of the high-level command stream latches Stopped.
const CMD_STALE: Duration = Duration::from_millis(300);

fn rpy(q: [f32; 4]) -> [f32; 3] {
    let [w, x, y, z] = q;
    [(2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y)), (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin(), yaw(q)]
}

struct Blend { from: [f32; 12], to: [f32; 12], t0: Instant, secs: f32 }

impl Blend {
    fn new(from: [f32; 12], to: [f32; 12], secs: f32) -> Blend { Blend { from, to, t0: Instant::now(), secs } }
    fn at(&self) -> ([f32; 12], bool) {
        let x = (self.t0.elapsed().as_secs_f32() / self.secs).min(1.0);
        let s = x * x * (3.0 - 2.0 * x);
        (std::array::from_fn(|i| self.from[i] + s * (self.to[i] - self.from[i])), x >= 1.0)
    }
}

fn serve() {
    use go1_proto::policy::{Action, Phase, PolicyCmd, PolicyStatus, GAIT_NAMES};
    let mut ctl = controller();
    let core = std::env::var("GO1_CORE").unwrap_or_else(|_| "192.168.123.161:8010".into());
    let listen = std::env::var("GO1_POLICY_LISTEN").unwrap_or_else(|_| "127.0.0.1:8011".into());
    go1_proto::lockout::simulation(&[&core]);
    let sock = UdpSocket::bind("127.0.0.1:0").expect("bind");
    sock.connect(&core).expect("connect");
    sock.set_nonblocking(true).unwrap();
    go1_proto::lockout::simulation(&[&listen]);
    let api = UdpSocket::bind(&listen).unwrap_or_else(|e| fail(&format!("bind {listen}: {e}")));
    api.set_nonblocking(true).unwrap();
    println!("go1-policy serve: commands on udp {listen}, go1-core at {core}");

    let mut b = [0u8; 512];
    let mut last: Option<CoreState> = None;
    let mut last_rx = Instant::now();
    let mut cmd = PolicyCmd::default();
    let mut cmd_at: Option<Instant> = None;
    let mut client = None;
    let mut phase = Phase::Passive;
    let mut blend: Option<Blend> = None;
    let mut settle: Option<Instant> = None;
    let mut hold = HeadingHold::default();
    let (mut seq, mut tick, mut sub_tick) = (0u32, 0u64, 0u64);
    let t0 = Instant::now();
    loop {
        let deadline = t0 + Duration::from_millis(20 * tick);
        if let Some(d) = deadline.checked_duration_since(Instant::now()) { std::thread::sleep(d); }
        tick += 1;
        if tick >= sub_tick { let _ = sock.send(&SUBSCRIBE_MAGIC); sub_tick = tick + 50; } // keep go1-core streaming
        while let Ok(n) = sock.recv(&mut b) {
            if let Some(s) = CoreState::decode(&b[..n]) { last = Some(s); last_rx = Instant::now(); }
        }
        // Never allow queued packets to conceal an expired command stream.
        if cmd_at.is_some_and(|t| t.elapsed() > CMD_STALE) { phase = Phase::Stopped; }
        for _ in 0..32 {
            let Ok((n, from)) = api.recv_from(&mut b) else { break };
            let Some(c) = PolicyCmd::decode(&b[..n]) else { phase = Phase::Stopped; break };
            if client.is_some_and(|owner| owner != from)
                || c.seq != cmd.seq.wrapping_add(1)
                || (client.is_none() && c.action != Action::Passive)
                || (phase == Phase::Passive && c.action == Action::Walk)
                || (last.is_none() && c.action != Action::Passive) {
                phase = Phase::Stopped;
                break;
            }
            cmd = c;
            cmd_at = Some(Instant::now());
            client = Some(from);
        }
        let Some(st) = last else { continue };
        let action = cmd.action;
        if st.fault != 0 || last_rx.elapsed() > Duration::from_millis(60) {
            phase = Phase::Stopped;
        }

        // Safety while driving.
        if !matches!(phase, Phase::Passive | Phase::Stopped) {
            let g = gravity(st.quat);
            let tilt = (-g[2]).clamp(-1.0, 1.0).acos();
            let why = if st.fault != 0 { format!("go1-core fault {}", st.fault) }
                else if last_rx.elapsed() > Duration::from_millis(60) { "state from go1-core is stale".into() }
                else if !tilt.is_finite() || tilt > 0.8 { format!("tilt {tilt:.2} rad") } else { String::new() };
            if !why.is_empty() { eprintln!("go1-policy: stopped: {why}; go1-core brakes"); phase = Phase::Stopped; }
        }

        // Transitions.
        let q_now = st.q;
        if action == Action::Passive && phase != Phase::Passive {
            phase = Phase::Stopped;
        }
        if phase == Phase::Stopped {
            // Software stop only. The core retains its own target timeout.
            let _ = sock.send(&STOP_MAGIC);
        }
        match (phase, action) {
            (Phase::Passive, Action::Stand) => { blend = Some(Blend::new(q_now, DEFAULT_Q, 3.0)); phase = Phase::StandingUp; }
            (Phase::StandingUp | Phase::Standing, Action::LieDown) => {
                let from = blend.as_ref().map_or(DEFAULT_Q, |b| b.at().0);
                blend = Some(Blend::new(from, LIE_Q, 3.0)); phase = Phase::LyingDown;
            }
            (Phase::Standing, Action::Walk) => { ctl.reset(); hold.reset(); settle = None; phase = Phase::Walking; }
            (Phase::Walking, Action::Walk) => settle = None,
            (Phase::Walking, a) => {
                // Leave walking gently: 1 s of the policy at zero speed, then blend.
                let since = *settle.get_or_insert_with(Instant::now);
                if since.elapsed() >= Duration::from_secs(1) {
                    settle = None;
                    match a {
                        Action::LieDown => { blend = Some(Blend::new(q_now, LIE_Q, 3.0)); phase = Phase::LyingDown; }
                        _ => { blend = Some(Blend::new(q_now, DEFAULT_Q, 0.5)); phase = Phase::StandingUp; }
                    }
                }
            }
            _ => {}
        }

        // Targets for this phase.
        let q = match phase {
            Phase::StandingUp | Phase::LyingDown => {
                let (q, done) = blend.as_ref().unwrap().at();
                if done { if phase == Phase::StandingUp { phase = Phase::Standing; } else { phase = Phase::Passive; } }
                Some(q)
            }
            Phase::Standing => Some(DEFAULT_Q),
            Phase::Walking => {
                let mut c = if settle.is_none() {
                    Command {
                        vx: cmd.vx.clamp(-MAX_VX, MAX_VX), vy: cmd.vy.clamp(-MAX_VY, MAX_VY), yaw: cmd.yaw.clamp(-MAX_YAW, MAX_YAW),
                        freq: if cmd.freq == 0.0 { 3.0 } else { cmd.freq.clamp(2.0, 4.0) },
                        foot_swing: if cmd.foot == 0.0 { 0.08 } else { cmd.foot.clamp(0.03, 0.35) },
                        height: cmd.height.clamp(-0.3, 0.3),
                        gait: Gait::parse(GAIT_NAMES[cmd.gait as usize % 4]).unwrap(),
                        ..Command::default()
                    }
                } else { Command::default() };
                c.yaw = hold.yaw_command(c.yaw, yaw(st.quat), DT);
                ctl.cmd = c;
                Some(ctl.step(&Sensors { quat: st.quat, q: st.q, dq: st.dq }))
            }
            Phase::Passive | Phase::Stopped => None,
        };
        if let Some(q) = q {
            seq += 1;
            let mut tg = Targets { seq, ..Default::default() };
            for i in 0..12 { tg.joints[i] = JointTarget { q: q[i], dq: 0.0, tau: 0.0, kp: KP, kd: KD }; }
            let _ = sock.send(&tg.encode());
        }
        if let Some(to) = client {
            let status = PolicyStatus { seq: cmd.seq, phase, core_fault: st.fault, soc: st.soc, rpy: rpy(st.quat), gyro: st.gyro, tick: tick as u32 };
            let _ = api.send_to(&status.encode(), to);
        }
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        Some("bench") => bench(),
        Some("run") => run(&args[1..]),
        Some("serve") => serve(),
        _ => fail("usage: go1-policy bench | serve | run [vx=] [vy=] [yaw=] [gait=trot|pronk|pace|bound] [freq=] [foot=] [height=] [secs=]"),
    }
}
