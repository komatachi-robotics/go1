//! go1-policy: run the learned walking policy through go1-core.
//!
//!   go1-policy bench
//!   go1-policy serve        daemon for go1d: PolicyCmd packets in, PolicyStatus out (go1_proto::policy)
//!   go1-policy run [vx=0] [vy=0] [yaw=0] [gait=trot|pronk|pace|bound] [freq=3] [foot=0.08] [height=0] [pitch=0] [roll=0] [secs=5]
//!
//!   go1-policy run jump=0.15 [dist=0.3]      one jump: rise 0.06-0.20 m, length 0-0.6 m
//!
//! Sequence: stand up from the measured pose (3 s), hold (1 s), policy (secs), blend to static stance and hold (1 s),
//! back to the start pose (3 s). Any fault or stale state stops sending, and go1-core brakes. go1-core also has the tilt limit.
//! Env: GO1_CORE (default 192.168.123.161:8010), GO1_POLICY (default models/walk.bin),
//!      GO1_JUMP_POLICY (default models/jump.bin), GO1_RISE_POLICY (get up after a fall; default models/rise.bin),
//!      GO1_BALANCE_POLICY (stand on two diagonal legs; default models/balance.bin),
//!      GO1_HEADING_HOLD (default 1: hold the commanded heading with the IMU; 0 = off),
//!      GO1_POLICY_LISTEN (serve; default 127.0.0.1:8011).

use go1_policy::walk::{self, Walk, BALANCE_UP, JUMP_HEIGHT, JUMP_LENGTH, JUMP_TIME};
use go1_policy::{gravity, yaw, MAX_YAW, Command, Gait, HeadingHold, LineHold, Policy, Ramp, Sensors, DEFAULT_Q, DT};
use go1_proto::core::{charge_permits_motion, CoreMode, CoreState, JointTarget, Targets, RECOVER_MAGIC, RELEASE_MAGIC, STOP_MAGIC, SUBSCRIBE_MAGIC, TILT_FAULT};
use go1_nav::odom::{Odometry, Sample};
use std::net::UdpSocket;
use std::time::{Duration, Instant};

/// Motor gains for a trick on three legs.
const LIFT_KP: f32 = 45.0;
const LIFT_KD: f32 = 1.0;
const MAX_VX: f32 = 2.0;
const MAX_VY: f32 = 0.6;
// A moving robot needs active foot placement to shed momentum before
// switching to a fixed stance. Fault and STOP paths bypass this transition.
const DECEL: f32 = 0.6;
const BLEND: f32 = 0.4;
const MAX_SECS: f32 = 20.0;
/// The jump policy balances for this long before and after a jump, s.
const JUMP_WAIT: f32 = 0.3;
const JUMP_REST: f32 = 0.6;
/// Getting up is over when the robot is upright and near the standing pose for this long, s.
const RISEN: f32 = 0.4;

fn controller() -> Policy {
    let path = std::env::var("GO1_POLICY").unwrap_or_else(|_| "models/walk.bin".into());
    Policy::load(&read_model(&path)).unwrap_or_else(|e| fail(&format!("{path}: {e}")))
}

fn jump_path() -> String { std::env::var("GO1_JUMP_POLICY").unwrap_or_else(|_| "models/jump.bin".into()) }

fn rise_path() -> String { std::env::var("GO1_RISE_POLICY").unwrap_or_else(|_| "models/rise.bin".into()) }

fn balance_path() -> String { std::env::var("GO1_BALANCE_POLICY").unwrap_or_else(|_| "models/balance.bin".into()) }

fn jumper() -> Walk { skill(&jump_path()) }

fn skill(path: &str) -> Walk {
    Walk::load(&read_model(path)).unwrap_or_else(|e| fail(&format!("{path}: {e}")))
}

/// Newest state from a core that let us try to get up. None while it still reports the fault.
fn recovered(sock: &UdpSocket) -> Option<CoreState> {
    let (mut packet, mut good) = ([0; 512], None);
    for _ in 0..10_000 {
        let Ok(n) = sock.recv(&mut packet) else { break };
        good = checked_state(&packet[..n], good.as_ref()).ok();
    }
    good
}

fn read_model(path: &str) -> Vec<u8> {
    use std::io::Read;
    let file = std::fs::File::open(path).unwrap_or_else(|e| fail(&format!("cannot open {path}: {e}")));
    let max = go1_policy::MAX_MODEL_BYTES as u64;
    let size = file.metadata().unwrap_or_else(|e| fail(&e.to_string())).len();
    if size > max { fail("policy file exceeds size limit"); }
    let mut bytes = Vec::with_capacity(size as usize);
    file.take(max + 1).read_to_end(&mut bytes).unwrap_or_else(|e| fail(&format!("cannot read {path}: {e}")));
    bytes
}

fn fail(m: &str) -> ! {
    eprintln!("go1-policy: {m}");
    std::process::exit(1)
}

fn bench() {
    let mut c = controller();
    let s = Sensors { quat: [1.0, 0.0, 0.0, 0.0], gyro: [0.0; 3], q: DEFAULT_Q, dq: [0.0; 12] };
    c.set(Command { vx: 0.5, ..Default::default() });
    for _ in 0..50 { c.try_step(&s); }
    let mut t: Vec<f64> = (0..1000).map(|_| { let t0 = Instant::now(); std::hint::black_box(c.try_step(&s)); t0.elapsed().as_secs_f64() * 1e6 }).collect();
    t.sort_by(|a, b| a.partial_cmp(b).unwrap());
    println!("policy step: median {:.0} us, p99 {:.0} us, max {:.0} us (budget 20000 us at 50 Hz)", t[500], t[990], t[999]);
}

/// The command, the seconds it lasts, and whether it is a jump.
fn parse(args: &[String]) -> (Command, f32, bool) {
    let mut c = Command::default();
    let (mut jump, mut dist) = (None, None);
    let mut secs = 5.0;
    for a in args {
        let (k, v) = a.split_once('=').unwrap_or_else(|| fail(&format!("option must be key=value: {a}")));
        if k == "gait" { c.gait = Gait::parse(v).unwrap_or_else(|| fail("gait must be trot, pronk, pace or bound")); continue; }
        let x: f32 = v.parse().ok().filter(|x: &f32| x.is_finite()).unwrap_or_else(|| fail(&format!("not a number: {a}")));
        let ok = match k {
            "jump" => { jump = Some(x); (JUMP_HEIGHT.0..=JUMP_HEIGHT.1).contains(&x) }
            "dist" => { dist = Some(x); (JUMP_LENGTH.0..=JUMP_LENGTH.1).contains(&x) }
            "vx" => { c.vx = x; x.abs() <= MAX_VX }
            "vy" => { c.vy = x; x.abs() <= MAX_VY }
            "yaw" => { c.yaw = x; x.abs() <= MAX_YAW }
            "freq" => { c.freq = x; (2.0..=4.0).contains(&x) }
            "foot" => { c.foot_swing = x; (0.03..=0.35).contains(&x) }
            "height" => { c.height = x; (-0.3..=0.3).contains(&x) }
            "pitch" => { c.pitch = x; x.abs() <= 0.25 }
            "roll" => { c.roll = x; x.abs() <= 0.2 }
            "secs" => { secs = x; x > 0.0 && x <= MAX_SECS }
            _ => fail(&format!("unknown option: {k}")),
        };
        if !ok { fail(&format!("{a} is outside the allowed range")); }
    }
    if dist.is_some() && jump.is_none() { fail("dist needs jump"); }
    if let Some(h) = jump {
        if c != Command::default() { fail("a jump takes only jump, dist and secs"); }
        (c.height, c.vx) = (h, dist.unwrap_or(0.0));
        secs = JUMP_WAIT + JUMP_TIME + JUMP_REST;
    }
    (c, secs, jump.is_some())
}

const POLICY_PERIOD: Duration = Duration::from_millis(20);
const STATE_DEADLINE: Duration = Duration::from_millis(60);

/// Validate every sample before replacing the previous one. Even a single
/// fault or a time reversal between two healthy packets must stop the run.
fn checked_state(packet: &[u8], prev: Option<&CoreState>) -> Result<CoreState, &'static str> {
    let st = CoreState::decode(packet).ok_or("malformed core state")?;
    if st.fault != 0 || st.mode > 1 { return Err("core stopped or faulted"); }
    if prev.is_some_and(|p| !(1..(1u32 << 31)).contains(&st.tick.wrapping_sub(p.tick))) {
        return Err("repeated or reversed core tick");
    }
    let norm = st.quat.iter().map(|q| q*q).sum::<f32>();
    if !charge_permits_motion(st.soc, st.mode == CoreMode::Active as u8) {
        return Err("battery unavailable or below reserve");
    }
    if !(0.95..=1.05).contains(&norm)
        || !st.gyro.iter().chain(&st.accel).chain(&st.q).chain(&st.dq).chain(&st.tau).all(|v| v.is_finite())
        || st.q.iter().all(|q| *q == 0.0) {
        return Err("invalid core measurements");
    }
    // No tilt check here. go1-core has the only limit: it must record a fall as a fall, and it
    // lets a lying robot get up.
    Ok(st)
}

type Record = Option<std::sync::mpsc::Sender<Vec<u8>>>;

/// GO1_RECORD=<file>: every 500 Hz state packet, one after the other. A thread of its own writes: a disk may be slow.
fn recorder() -> Record {
    use std::io::Write;
    let path = std::env::var("GO1_RECORD").ok()?;
    let file = std::fs::File::create(&path).unwrap_or_else(|e| fail(&format!("cannot write {path}: {e}")));
    let (tx, rx) = std::sync::mpsc::channel::<Vec<u8>>();
    std::thread::spawn(move || {
        let mut out = std::io::BufWriter::new(file);
        while let Ok(b) = rx.recv() {
            if out.write_all(&b).is_err() { return; }
            if b.is_empty() { let _ = out.flush(); }
        }
    });
    Some(tx)
}

fn update_state(sock: &UdpSocket, last: &mut Option<CoreState>, at: &mut Instant, odom: &mut Odometry, record: &Record) -> Result<(), &'static str> {
    // Test elapsed time before draining. Buffered data cannot revive a stalled policy.
    if last.is_some() && at.elapsed() > STATE_DEADLINE { return Err("core telemetry expired"); }
    let mut packet = [0; 512];
    for _ in 0..32 {
        match sock.recv(&mut packet) {
            Ok(n) => {
                // The last good state stays, with the new fault, so the control page can show the reason.
                if let (Some(l), Some(s)) = (last.as_mut(), CoreState::decode(&packet[..n])) { l.fault = s.fault; }
                if let Some(r) = record { let _ = r.send(packet[..n].to_vec()); }
                let new = checked_state(&packet[..n], last.as_ref())?;
                // Every 500 Hz sample counts: feet touch down between policy steps.
                if let Some(old) = last.as_ref() {
                    let dt = new.tick.wrapping_sub(old.tick) as f32 * 0.002;
                    odom.update(&Sample { quat: new.quat, gyro: new.gyro, accel: new.accel, q: &new.q, dq: &new.dq, tau: &new.tau }, dt);
                }
                *last = Some(new);
                *at = Instant::now();
            }
            Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => return Ok(()),
            Err(_) => return Err("core receive failed"),
        }
    }
    Err("core backlog exceeded limit")
}

/// After a stop: the last good pose stays, but the reason and the remote stay current. The remote can then
/// ask to get up or to start again.
fn watch_stopped(sock: &UdpSocket, last: &mut Option<CoreState>, at: &mut Instant, record: &Record) {
    let mut packet = [0; 512];
    for _ in 0..64 {
        let Ok(n) = sock.recv(&mut packet) else { break };
        let Some(s) = CoreState::decode(&packet[..n]) else { continue };
        if let Some(r) = record { let _ = r.send(packet[..n].to_vec()); }
        let l = last.get_or_insert(s);
        (l.fault, l.remote, *at) = (s.fault, s.remote, Instant::now());
    }
    if at.elapsed() > STATE_DEADLINE { if let Some(l) = last { l.remote = None; } }
}

fn run(args: &[String]) {
    let (cmd, secs, jump) = parse(args);
    let core = std::env::var("GO1_CORE").unwrap_or_else(|_| "127.0.0.1:8010".into());
    go1_proto::lockout::simulation(&[&core]);
    let mut ctl = controller();
    let mut jumper = jump.then(jumper);
    if let Some(j) = &mut jumper { j.start_jump(JUMP_WAIT); }
    let (kp, kd) = if jump { (walk::KP, walk::KD) } else { ctl.gains() };
    if !ctl.supports(cmd.gait) { fail("this policy only trots; use GO1_POLICY=models/wtw.bin for other gaits"); }
    let sock = UdpSocket::bind("127.0.0.1:0").expect("bind");
    sock.connect(&core).expect("connect");
    sock.set_read_timeout(Some(Duration::from_millis(200))).unwrap();
    let mut b = [0u8; 512];
    sock.send(&SUBSCRIBE_MAGIC).unwrap();
    let first = sock.recv(&mut b).ok().and_then(|n| checked_state(&b[..n], None).ok());
    let Some(first) = first else { fail(&format!("no state from go1-core at {core}: not moving")) };
    if first.mode != 0 { fail("core is not passive"); }
    sock.set_nonblocking(true).unwrap();
    println!("command {cmd:?}, {secs} s");

    let q0 = first.q;
    let (t_up, t_hold) = (3.0f32, 1.0f32);
    let t_walk = t_up + t_hold;
    let (t_settle, t_end) = (t_walk + secs, t_walk + secs + 1.0);
    let t_done = t_end + 3.0;
    let blend = |a: &[f32; 12], b: &[f32; 12], x: f32| { let s = x * x * (3.0 - 2.0 * x); std::array::from_fn(|i| a[i] + s * (b[i] - a[i])) };

    let mut odom = Odometry::default();
    let mut latest = Some(first);
    let mut last_rx = Instant::now();
    let (mut seq, mut worst_us, mut max_tilt) = (0u32, 0f64, 0f32);
    let mut q_end = DEFAULT_Q;
    let slow = if jump { 0.0 } else { DECEL };
    let stationary = !jump && cmd.vx == 0.0 && cmd.vy == 0.0 && cmd.yaw == 0.0;
    let t0 = Instant::now();
    let mut tick = 0u32;
    let mut stop = None;
    let mut hold = HeadingHold::default();
    let hold_on = std::env::var("GO1_HEADING_HOLD").map(|v| v != "0").unwrap_or(true);
    loop {
        let deadline = t0 + Duration::from_millis(20 * tick as u64);
        if let Some(d) = deadline.checked_duration_since(Instant::now()) { std::thread::sleep(d); }
        tick += 1;
        if let Err(why) = update_state(&sock, &mut latest, &mut last_rx, &mut odom, &None) {
            let fault = latest.and_then(|s| go1_proto::core::fault_text(s.fault));
            stop = Some(fault.map_or(why.to_owned(), |f| format!("{why}: {f}")));
            break;
        }
        let last = latest.unwrap();
        let t = t0.elapsed().as_secs_f32();
        let g = gravity(last.quat);
        let tilt = (-g[2]).clamp(-1.0, 1.0).acos();
        max_tilt = max_tilt.max(tilt);
        if t >= t_done { break; }

        let started = Instant::now();
        let (q, kp, kd) = if t < t_up {
            (blend(&q0, &DEFAULT_Q, t / t_up), kp, kd)
        } else if t < t_walk || (stationary && t < t_end) {
            (DEFAULT_Q, kp, kd)
        } else if let Some(j) = jumper.as_mut().filter(|_| t < t_settle) {
            let Some(q) = j.try_step(&Sensors { quat: last.quat, gyro: last.gyro, q: last.q, dq: last.dq }, &cmd) else {
                stop = Some("invalid policy input or action".into());
                break;
            };
            q_end = q;
            (q, kp, kd)
        } else if t < t_settle + slow {
            let mut c = if t < t_settle { cmd } else { Command::default() };
            if hold_on { c.yaw = hold.yaw_command(c.yaw, yaw(last.quat), DT); }
            ctl.set(c);
            let Some(q) = ctl.try_step(&Sensors { quat: last.quat, gyro: last.gyro, q: last.q, dq: last.dq }) else {
                stop = Some("invalid policy input or action".into());
                break;
            };
            q_end = q;
            (q, kp, kd)
        } else if t < t_end {
            (blend(&q_end, &DEFAULT_Q, ((t - t_settle - slow) / BLEND).clamp(0.0, 1.0)), kp, kd)
        } else {
            (blend(&DEFAULT_Q, &q0, (t - t_end) / 3.0), kp, kd)
        };
        worst_us = worst_us.max(started.elapsed().as_secs_f64() * 1e6);
        if deadline.elapsed() >= POLICY_PERIOD {
            stop = Some("missed policy deadline".into());
            break;
        }
        seq += 1;
        let mut tg = Targets { seq, ..Default::default() };
        for i in 0..12 { tg.joints[i] = JointTarget { q: q[i], dq: 0.0, tau: 0.0, kp, kd }; }
        let _ = sock.send(&tg.encode());
    }
    println!("worst compute per step {worst_us:.0} us; max tilt {max_tilt:.2} rad; end mode {} fault {}", latest.unwrap().mode, latest.unwrap().fault);
    if let Some(why) = stop {
        let _ = sock.send(&STOP_MAGIC);
        fail(&format!("stopped at {:.1} s: {why}; go1-core brakes", t0.elapsed().as_secs_f32()));
    }
}

/// Lying pose, robot order: legs folded under the body (calf at go1-core's limit).
const LIE_Q: [f32; 12] = [-0.1, 1.2, -2.7, 0.1, 1.2, -2.7, -0.1, 1.2, -2.7, 0.1, 1.2, -2.7];
/// Loss of the high-level command stream latches Stopped.
/// Time for go1-core to be ready again after lying down.
const REST: Duration = Duration::from_secs(1);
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

/// Latch the stop and print the first reason.
fn halt(phase: &mut go1_proto::policy::Phase, why: &str) {
    use go1_proto::policy::Phase;
    if *phase != Phase::Stopped { eprintln!("go1-policy: stopped: {why}"); }
    *phase = Phase::Stopped;
}

fn serve() {
    use go1_proto::policy::{Action, Phase, PolicyCmd, PolicyStatus, BALANCES, BALANCE_REST, BALANCE_STIFFEN, BALANCE_WAIT, GAIT_NAMES, TRICKS};
    let core = std::env::var("GO1_CORE").unwrap_or_else(|_| "127.0.0.1:8010".into());
    let listen = std::env::var("GO1_POLICY_LISTEN").unwrap_or_else(|_| "127.0.0.1:8011".into());
    go1_proto::lockout::local_or_robot(&[&core, &listen]);
    let mut ctl = controller();
    // Walking works without the jump model; a jump command then does nothing.
    let mut jumper = std::path::Path::new(&jump_path()).exists().then(jumper);
    let mut riser = std::path::Path::new(&rise_path()).exists().then(|| skill(&rise_path()));
    let mut balancer = std::path::Path::new(&balance_path()).exists().then(|| skill(&balance_path()));
    let (mut rise_ready, mut risen) = (true, 0.0f32);
    let (mut jump, mut jump_ready) = (Command::default(), true);
    let (kp, kd) = ctl.gains();
    let sock = UdpSocket::bind("127.0.0.1:0").expect("bind");
    sock.connect(&core).expect("connect");
    sock.set_nonblocking(true).unwrap();
    let api = UdpSocket::bind(&listen).unwrap_or_else(|e| fail(&format!("bind {listen}: {e}")));
    api.set_nonblocking(true).unwrap();
    println!("go1-policy serve: commands on udp {listen}, go1-core at {core}");

    let mut b = [0u8; 512];
    let mut last: Option<CoreState> = None;
    let record = recorder();
    let (mut odom, mut origin) = (Odometry::default(), None);
    let mut last_rx = Instant::now();
    let mut cmd = PolicyCmd::default();
    let mut cmd_at: Option<Instant> = None;
    let mut client = None;
    let mut phase = Phase::Passive;
    let mut blend: Option<Blend> = None;
    let mut lying: Option<Instant> = None;
    let mut slowing: Option<Instant> = None;
    let mut balance = None;
    let (mut trick, mut trick_ready) = (Instant::now(), true);
    let (mut hold, mut line, mut ramp) = (HeadingHold::default(), LineHold::default(), Ramp::default());
    let (mut seq, mut tick, mut sub_tick) = (0u32, 0u64, 0u64);
    let t0 = Instant::now();
    loop {
        let deadline = t0 + Duration::from_millis(20 * tick);
        if let Some(d) = deadline.checked_duration_since(Instant::now()) { std::thread::sleep(d); }
        tick += 1;
        let woke = deadline.elapsed();
        if tick % 50 == 0 { if let Some(r) = &record { let _ = r.send(Vec::new()); } } // write to the disk once per second
        if tick >= sub_tick { let _ = sock.send(&SUBSCRIBE_MAGIC); sub_tick = tick + 50; } // keep go1-core streaming
        // After a fall: ask go1-core until it accepts. No stop packets meanwhile.
        let recover = phase == Phase::Stopped && cmd.action == Action::GetUp && rise_ready && riser.is_some()
            && last.is_some_and(|s| s.fault == TILT_FAULT);
        if recover {
            if let Some(s) = recovered(&sock) {
                (last, last_rx, phase, rise_ready, risen) = (Some(s), Instant::now(), Phase::GettingUp, false, 0.0);
                riser.as_mut().unwrap().reset();
            } else {
                let _ = sock.send(&RECOVER_MAGIC);
            }
        } else if phase == Phase::Stopped {
            watch_stopped(&sock, &mut last, &mut last_rx, &record);
        } else if let Err(why) = update_state(&sock, &mut last, &mut last_rx, &mut odom, &record) {
            halt(&mut phase, why);
            let _ = sock.send(&STOP_MAGIC);
        }
        // Never allow queued packets to conceal an expired command stream.
        if cmd_at.is_some_and(|t| t.elapsed() > CMD_STALE) { halt(&mut phase, "command stream expired"); }
        for _ in 0..32 {
            let Ok((n, from)) = api.recv_from(&mut b) else { break };
            let Some(c) = PolicyCmd::decode(&b[..n]) else { halt(&mut phase, "malformed command"); break };
            if client.is_some_and(|owner| owner != from)
                // go1d may have sent packets before this program listened: the first number is free.
                || (client.is_some() && c.seq != cmd.seq.wrapping_add(1))
                || (client.is_none() && c.action != Action::Passive)
                || (phase == Phase::Passive && matches!(c.action, Action::Walk | Action::Jump))
                || (last.is_none() && c.action != Action::Passive) {
                halt(&mut phase, "command refused: wrong sender, order or state");
                break;
            }
            cmd = c;
            // A gait this policy does not have: slow down and stand. A latched stop would drop the robot.
            if !Gait::parse(GAIT_NAMES[c.gait as usize % 4]).is_some_and(|g| ctl.supports(g)) && c.action == Action::Walk { cmd.action = Action::Stand; }
            cmd_at = Some(Instant::now());
            client = Some(from);
        }
        let Some(st) = last else { continue };
        let action = if cmd.action == Action::Walk && [cmd.vx, cmd.vy, cmd.yaw, cmd.height] == [0.0; 4] {
            Action::Stand
        } else {
            cmd.action
        };
        if action != Action::Jump { jump_ready = true; }
        if action != Action::Trick { trick_ready = true; }
        if action != Action::GetUp { rise_ready = true; }
        // Transitions.
        let q_now = st.q;
        if action == Action::Passive && phase != Phase::Passive {
            halt(&mut phase, "passive command");
        }
        if phase == Phase::Stopped && !recover {
            // Software stop only. The core retains its own target timeout.
            let _ = sock.send(&STOP_MAGIC);
        }
        match (phase, action) {
            (Phase::Passive, Action::Stand) if lying.is_none_or(|t: Instant| t.elapsed() > REST) => { blend = Some(Blend::new(q_now, DEFAULT_Q, 3.0)); phase = Phase::StandingUp; }
            (Phase::StandingUp | Phase::Standing, Action::LieDown) => {
                let from = blend.as_ref().map_or(DEFAULT_Q, |b| b.at().0);
                blend = Some(Blend::new(from, LIE_Q, 3.0)); phase = Phase::LyingDown;
            }
            (Phase::Standing, Action::Walk) => { ctl.reset(); hold.reset(); line.reset(); ramp.clear(); phase = Phase::Walking; }
            (Phase::Standing, Action::Jump) if jump_ready => if let Some(j) = &mut jumper {
                jump = Command { height: cmd.height.clamp(JUMP_HEIGHT.0, JUMP_HEIGHT.1), vx: cmd.vx.clamp(JUMP_LENGTH.0, JUMP_LENGTH.1), ..Command::default() };
                j.start_jump(JUMP_WAIT);
                (phase, jump_ready) = (Phase::Jumping, false);
            },
            (Phase::Standing, Action::Trick) if trick_ready => {
                balance = BALANCES.iter().find(|b| b.0 == TRICKS[cmd.gait as usize].0);
                (trick, trick_ready) = (Instant::now(), false);
                // Without the network it cannot balance: it stays on four legs.
                if balance.is_none() || balancer.is_some() { phase = Phase::Trick; }
                if let Some(b) = &mut balancer { b.start_balance(); }
            }
            // Ended early: from the pose it has now.
            (Phase::Trick, Action::Stand | Action::Walk | Action::Jump) => { blend = Some(Blend::new(q_now, DEFAULT_Q, 0.8)); phase = Phase::StandingUp; }
            (Phase::Trick, Action::LieDown) => { blend = Some(Blend::new(q_now, LIE_Q, 3.0)); phase = Phase::LyingDown; }
            (Phase::Walking, Action::Walk) => slowing = None,
            (Phase::Walking, Action::Stand | Action::LieDown | Action::Jump | Action::Trick) => {
                let started = slowing.get_or_insert_with(Instant::now);
                if started.elapsed().as_secs_f32() >= DECEL {
                    slowing = None;
                    if action == Action::LieDown {
                        blend = Some(Blend::new(q_now, LIE_Q, 3.0));
                        phase = Phase::LyingDown;
                    } else {
                        blend = Some(Blend::new(q_now, DEFAULT_Q, BLEND));
                        phase = Phase::StandingUp;
                    }
                }
            }
            _ => {}
        }

        // Targets for this phase.
        let q = match phase {
            Phase::StandingUp | Phase::LyingDown => {
                let (q, done) = blend.as_ref().unwrap().at();
                if done { if phase == Phase::StandingUp { phase = Phase::Standing; } else { phase = Phase::Passive; lying = Some(Instant::now()); } }
                Some(q)
            }
            Phase::Standing => Some(DEFAULT_Q),
            // The balance network runs from start to end; two feet are up only in the middle.
            Phase::Trick if balance.is_some() && trick.elapsed().as_secs_f32() < BALANCE_STIFFEN => Some(DEFAULT_Q),
            Phase::Trick if balance.is_some() => {
                let ((_, side, up), t) = (balance.unwrap(), trick.elapsed().as_secs_f32() - BALANCE_STIFFEN);
                let height = if (BALANCE_WAIT..BALANCE_WAIT + up).contains(&t) { BALANCE_UP } else { 0.0 };
                let order = Command { vy: *side, height, foot_swing: 0.0, ..Command::default() };
                let action = balancer.as_mut().unwrap().try_step(&Sensors { quat: st.quat, gyro: st.gyro, q: st.q, dq: st.dq }, &order);
                if t >= BALANCE_WAIT + up + BALANCE_REST {
                    blend = action.map(|q| Blend::new(q, DEFAULT_Q, BLEND));
                    phase = Phase::StandingUp;
                }
                if action.is_none() {
                    halt(&mut phase, "invalid policy input or action");
                    let _ = sock.send(&STOP_MAGIC);
                }
                action
            }
            Phase::Trick => Some(go1_policy::pose::trick(cmd.gait as usize, trick.elapsed().as_secs_f32()).unwrap_or_else(|| { phase = Phase::Standing; DEFAULT_Q })),
            Phase::Walking => {
                let mut c = Command {
                    vx: cmd.vx.clamp(-MAX_VX, MAX_VX), vy: cmd.vy.clamp(-MAX_VY, MAX_VY), yaw: cmd.yaw.clamp(-MAX_YAW, MAX_YAW),
                    freq: if cmd.freq == 0.0 { 3.0 } else { cmd.freq.clamp(2.0, 4.0) },
                    foot_swing: if cmd.foot == 0.0 { 0.08 } else { cmd.foot.clamp(0.03, 0.35) },
                    height: cmd.height.clamp(-0.3, 0.3),
                    gait: Gait::parse(GAIT_NAMES[cmd.gait as usize % 4]).unwrap(),
                    ..Command::default()
                };
                if slowing.is_some() { c = Command { foot_swing: c.foot_swing, ..Command::default() }; }
                [c.vx, c.vy, c.yaw] = ramp.step([c.vx, c.vy, c.yaw], DT);
                c.vy += line.vy_command(c.vy == 0.0 && c.yaw == 0.0, [odom.position[0], odom.position[1]], yaw(st.quat));
                c.yaw = hold.yaw_command(c.yaw, yaw(st.quat), DT);
                ctl.set(c);
                let action = ctl.try_step(&Sensors { quat: st.quat, gyro: st.gyro, q: st.q, dq: st.dq });
                if action.is_none() {
                    halt(&mut phase, "invalid policy input or action");
                    let _ = sock.send(&STOP_MAGIC);
                }
                action
            }
            // go1-core ends a try that takes too long.
            Phase::GettingUp => {
                let action = riser.as_mut().unwrap().try_step(&Sensors { quat: st.quat, gyro: st.gyro, q: st.q, dq: st.dq }, &Command { foot_swing: 0.0, ..Command::default() });
                let near = st.q.iter().zip(&DEFAULT_Q).all(|(a, b)| (a - b).abs() < 0.35);
                risen = if near && gravity(st.quat)[2] < -0.95 { risen + DT } else { 0.0 };
                if risen >= RISEN {
                    blend = action.map(|q| Blend::new(q, DEFAULT_Q, BLEND));
                    phase = Phase::StandingUp;
                }
                if action.is_none() {
                    halt(&mut phase, "invalid policy input or action");
                    let _ = sock.send(&STOP_MAGIC);
                }
                action
            }
            // A jump always runs to its landing. Only a fault or Passive ends it early.
            Phase::Jumping => {
                let j = jumper.as_mut().unwrap();
                let action = j.try_step(&Sensors { quat: st.quat, gyro: st.gyro, q: st.q, dq: st.dq }, &jump);
                if j.jump_clock().is_some_and(|t| t >= JUMP_TIME + JUMP_REST) {
                    blend = action.map(|q| Blend::new(q, DEFAULT_Q, BLEND));
                    phase = Phase::StandingUp;
                }
                if action.is_none() {
                    halt(&mut phase, "invalid policy input or action");
                    let _ = sock.send(&STOP_MAGIC);
                }
                action
            }
            Phase::Passive | Phase::Stopped => None,
        };
        if q.is_some() && deadline.elapsed() >= POLICY_PERIOD {
            // Woke late: the computer was busy. Otherwise this program was slow.
            halt(&mut phase, &format!("missed policy deadline: woke {:.1} ms late, done after {:.1} ms", woke.as_secs_f32() * 1e3, deadline.elapsed().as_secs_f32() * 1e3));
            let _ = sock.send(&STOP_MAGIC);
        } else if let Some(q) = q {
            seq += 1;
            let mut tg = Targets { seq, ..Default::default() };
            let (kp, kd) = if matches!(phase, Phase::Jumping | Phase::GettingUp) { (walk::KP, walk::KD) } else { (kp, kd) };
            let stiff = if phase == Phase::Trick { go1_policy::pose::stiff(cmd.gait as usize, trick.elapsed().as_secs_f32()) } else { 0.0 };
            let (kp, kd) = (kp + stiff * (LIFT_KP - kp), kd + stiff * (LIFT_KD - kd));
            for i in 0..12 { tg.joints[i] = JointTarget { q: q[i], dq: 0.0, tau: 0.0, kp, kd }; }
            let _ = sock.send(&tg.encode());
        }
        // Down after lying down: hand the motors back, so that this is not a fault and it can stand up again.
        if phase == Phase::Passive && st.mode == CoreMode::Active as u8 { let _ = sock.send(&RELEASE_MAGIC); }
        if let Some(to) = client {
            // Heading and position from the pose at the start.
            let mut rpy = rpy(st.quat);
            let (s, c) = origin.get_or_insert(rpy[2]).sin_cos();
            rpy[2] = go1_nav::wrap(rpy[2] - origin.unwrap());
            let level = |v: [f32; 3]| [c * v[0] + s * v[1], c * v[1] - s * v[0], v[2]];
            let status = PolicyStatus { seq: cmd.seq, phase, core_fault: st.fault, soc: st.soc, rpy, gyro: st.gyro, tick: tick as u32,
                                        position: level(odom.position), velocity: level(odom.velocity), remote: st.remote, joints: st.q,
                                        torque: st.tau, feet: st.feet, accel: st.accel, hottest: st.hottest };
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
