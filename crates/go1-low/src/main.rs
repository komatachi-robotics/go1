//! go1-low: test tool for the joint-level link. Robot on a stand, legs free.
//!
//!   go1-low probe                    zero torque, zero gains; prints what comes back
//!   go1-low wiggle <joint> <rad>     holds ONE joint softly and swings it +-rad for 4 s
//!
//! Joints: 0..11 = FR, FL, RR, RL x (hip, thigh, calf). GO1_MCU overrides 192.168.123.10:8007.

use go1_proto::low::{LowCmd, LowState, MotorCmd, LOW_STATE_LEN};
use std::net::UdpSocket;
use std::time::{Duration, Instant};

const MAX_SWING: f32 = 0.3; // rad
const KP: f32 = 25.0; // 0.3 rad error gives 7.5 N.m
const KD: f32 = 1.0;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mcu = std::env::var("GO1_MCU").unwrap_or_else(|_| "192.168.123.10:8007".into());
    go1_proto::lockout::simulation(&[&mcu]);
    let sock = UdpSocket::bind("127.0.0.1:0").expect("bind");
    sock.connect(&mcu).expect("connect");
    sock.set_read_timeout(Some(Duration::from_millis(20))).unwrap();
    let mut buf = [0u8; 2048];
    let mut recv = |sock: &UdpSocket| -> Option<(usize, Option<LowState>)> {
        let n = sock.recv(&mut buf).ok()?;
        Some((n, LowState::decode(&buf[..n])))
    };

    match args.first().map(String::as_str) {
        Some("probe") => {
            let pkt = LowCmd::default().encode();
            let (mut got, mut last_len, mut last) = (0, 0, None);
            for _ in 0..100 {
                sock.send(&pkt).expect("send");
                if let Some((n, st)) = recv(&sock) {
                    got += 1;
                    last_len = n;
                    if st.is_some() { last = st; }
                }
                std::thread::sleep(Duration::from_millis(2));
            }
            println!("sent 100, replies {got}, last reply {last_len} bytes (decoder expects {LOW_STATE_LEN})");
            if let Ok(path) = std::env::var("GO1_LOW_DUMP") {
                std::fs::write(&path, &buf[..last_len]).expect("dump");
            }
            if got > 0 && last.is_none() {
                println!("head: {:02x?}", &buf[..last_len.min(24)]);
            }
            if let Some(s) = last {
                println!("rpy {:?} soc {} tick {} feet {:?}", s.rpy, s.battery.soc, s.tick, s.foot_force);
                for (i, m) in s.motors.iter().enumerate() {
                    println!("joint {i:2}: q {:+.3} dq {:+.3} tau {:+.2} temp {}", m.q, m.dq, m.tau, m.temperature);
                }
            }
        }
        Some("wiggle") => {
            let joint: usize = args.get(1).and_then(|s| s.parse().ok()).filter(|j| *j < 12).expect("joint 0..11");
            let amp: f32 = args.get(2).and_then(|s| s.parse().ok()).expect("amplitude in rad");
            let amp = amp.clamp(-MAX_SWING, MAX_SWING);
            // Read the present angle first. No state, no motion.
            let zero = LowCmd::default().encode();
            let mut q0 = None;
            for _ in 0..200 {
                sock.send(&zero).unwrap();
                if let Some((_, Some(s))) = recv(&sock) { q0 = Some(s.motors[joint].q); }
                std::thread::sleep(Duration::from_millis(2));
            }
            let Some(q0) = q0 else { eprintln!("no joint state: not moving"); std::process::exit(1) };
            if !(q0.abs() < 3.0) { eprintln!("joint angle {q0} not plausible: not moving"); std::process::exit(1) }
            println!("joint {joint} at {q0:+.3} rad; swing +-{amp} rad for 4 s, kp {KP} kd {KD}");
            let t0 = Instant::now();
            let (mut lo, mut hi, mut lost) = (q0, q0, 0u32);
            loop {
                let t = t0.elapsed().as_secs_f32();
                if t > 4.0 { break; }
                // Fade in and out over 0.5 s so the start and the end are smooth.
                let fade = (t / 0.5).min(1.0).min((4.0 - t) / 0.5).max(0.0);
                let target = q0 + amp * fade * (2.0 * std::f32::consts::PI * 0.5 * t).sin();
                let mut cmd = LowCmd::default();
                cmd.motors[joint] = MotorCmd { q: target, dq: 0.0, tau: 0.0, kp: KP * fade.max(0.2), kd: KD };
                sock.send(&cmd.encode()).unwrap();
                match recv(&sock) {
                    Some((_, Some(s))) => { let q = s.motors[joint].q; lo = lo.min(q); hi = hi.max(q); lost = 0; }
                    _ => { lost += 1; if lost > 50 { eprintln!("state lost: stop"); break; } }
                }
                std::thread::sleep(Duration::from_millis(2));
            }
            for _ in 0..100 { sock.send(&zero).unwrap(); std::thread::sleep(Duration::from_millis(2)); }
            println!("measured range {lo:+.3} .. {hi:+.3} rad (moved {:.3})", hi - lo);
        }
        Some("core-swing") => {
            // As a policy does it: targets at 50 Hz to go1-core, which runs the 500 Hz loop and the safety layer.
            use go1_proto::core::{CoreState, JointTarget, Targets, SUBSCRIBE_MAGIC};
            let joint: usize = args.get(1).and_then(|s| s.parse().ok()).filter(|j| *j < 12).expect("joint 0..11");
            let amp: f32 = args.get(2).and_then(|s| s.parse::<f32>().ok()).expect("amplitude in rad").clamp(-MAX_SWING, MAX_SWING);
            let core = std::env::var("GO1_CORE").unwrap_or_else(|_| "192.168.123.161:8010".into());
            go1_proto::lockout::simulation(&[&core]);
            let sock = UdpSocket::bind("127.0.0.1:0").expect("bind");
            sock.connect(&core).expect("connect");
            sock.set_read_timeout(Some(Duration::from_millis(200))).unwrap();
            let mut b = [0u8; 512];
            sock.send(&SUBSCRIBE_MAGIC).unwrap();
            let first = sock.recv(&mut b).ok().and_then(|n| CoreState::decode(&b[..n]));
            let Some(first) = first else { eprintln!("no state from go1-core at {core}: not moving"); std::process::exit(1) };
            let q0 = first.q[joint];
            println!("go1-core mode {} fault {}; joint {joint} at {q0:+.3} rad; swing +-{amp} rad for 4 s", first.mode, first.fault);
            sock.set_nonblocking(true).unwrap();
            let t0 = Instant::now();
            let (mut lo, mut hi, mut states, mut seq, mut mode, mut fault) = (q0, q0, 0u32, 0u32, 0u8, 0u8);
            let mut next = Duration::ZERO;
            while t0.elapsed().as_secs_f32() < 4.0 {
                if t0.elapsed() >= next {
                    next += Duration::from_millis(20);
                    let t = t0.elapsed().as_secs_f32();
                    let fade = (t / 0.5).min(1.0).min((4.0 - t) / 0.5).max(0.0);
                    seq += 1;
                    let mut tg = Targets { seq, ..Default::default() };
                    tg.joints[joint] = JointTarget { q: q0 + amp * fade * (std::f32::consts::PI * t).sin(), dq: 0.0, tau: 0.0, kp: KP, kd: KD };
                    sock.send(&tg.encode()).unwrap();
                }
                while let Ok(n) = sock.recv(&mut b) {
                    if let Some(s) = CoreState::decode(&b[..n]) {
                        states += 1;
                        lo = lo.min(s.q[joint]);
                        hi = hi.max(s.q[joint]);
                        (mode, fault) = (s.mode, s.fault);
                    }
                }
                std::thread::sleep(Duration::from_micros(500));
            }
            // Stop sending: go1-core must brake by itself after 100 ms.
            std::thread::sleep(Duration::from_millis(300));
            let mut after = mode;
            while let Ok(n) = sock.recv(&mut b) {
                if let Some(s) = CoreState::decode(&b[..n]) { after = s.mode; states += 1; }
            }
            println!("measured range {lo:+.3} .. {hi:+.3} rad (moved {:.3}); state packets {:.0} Hz; mode while driving {mode}, fault {fault}; mode 300 ms after the last target: {after} (2 = braked)", hi - lo, states as f32 / 4.3);
        }
        Some("core-stand") => {
            // All 12 joints through go1-core: present pose -> stand pose (3 s), hold (3 s), back (3 s), release.
            use go1_proto::core::{CoreState, JointTarget, Targets, SUBSCRIBE_MAGIC};
            const POSE: [f32; 12] = [-0.1, 0.8, -1.5, 0.1, 0.8, -1.5, -0.1, 1.0, -1.5, 0.1, 1.0, -1.5];
            let core = std::env::var("GO1_CORE").unwrap_or_else(|_| "192.168.123.161:8010".into());
            go1_proto::lockout::simulation(&[&core]);
            let sock = UdpSocket::bind("127.0.0.1:0").expect("bind");
            sock.connect(&core).expect("connect");
            sock.set_read_timeout(Some(Duration::from_millis(200))).unwrap();
            let mut b = [0u8; 512];
            sock.send(&SUBSCRIBE_MAGIC).unwrap();
            let first = sock.recv(&mut b).ok().and_then(|n| CoreState::decode(&b[..n]));
            let Some(first) = first else { eprintln!("no state from go1-core at {core}: not moving"); std::process::exit(1) };
            if first.fault != 0 { eprintln!("go1-core has fault {}: not moving", first.fault); std::process::exit(1) }
            let q0 = first.q;
            println!("start pose {:?}", q0.map(|v| (v * 100.0).round() / 100.0));
            sock.set_nonblocking(true).unwrap();
            let t0 = Instant::now();
            let mut last = first;
            let (mut seq, mut worst_err, mut max_tau, mut held) = (0u32, 0f32, 0f32, [0f32; 12]);
            let mut next = Duration::ZERO;
            loop {
                let t = t0.elapsed().as_secs_f32();
                if t > 9.0 { break; }
                // 0..1 blend toward the stand pose, smooth at both ends
                let x = if t < 3.0 { t / 3.0 } else if t < 6.0 { 1.0 } else { (9.0 - t) / 3.0 };
                let a = x * x * (3.0 - 2.0 * x);
                if t0.elapsed() >= next {
                    next += Duration::from_millis(20);
                    seq += 1;
                    let mut tg = Targets { seq, ..Default::default() };
                    for i in 0..12 {
                        tg.joints[i] = JointTarget { q: q0[i] + a * (POSE[i] - q0[i]), dq: 0.0, tau: 0.0, kp: 30.0, kd: 1.0 };
                    }
                    sock.send(&tg.encode()).unwrap();
                }
                while let Ok(n) = sock.recv(&mut b) {
                    if let Some(s) = CoreState::decode(&b[..n]) { last = s; }
                }
                if last.fault != 0 { eprintln!("go1-core fault {} at {t:.1} s: stop", last.fault); break; }
                for i in 0..12 { max_tau = max_tau.max(last.tau[i].abs()); }
                if (4.0..6.0).contains(&t) {
                    for i in 0..12 { worst_err = worst_err.max((last.q[i] - POSE[i]).abs()); }
                    held = last.q;
                }
                std::thread::sleep(Duration::from_micros(500));
            }
            std::thread::sleep(Duration::from_millis(300));
            while let Ok(n) = sock.recv(&mut b) { if let Some(s) = CoreState::decode(&b[..n]) { last = s; } }
            println!("held pose  {:?}", held.map(|v| (v * 100.0).round() / 100.0));
            println!("worst angle error while holding {worst_err:.3} rad; highest joint torque {max_tau:.1} N.m; end mode {} fault {}", last.mode, last.fault);
            println!("end pose   {:?}", last.q.map(|v| (v * 100.0).round() / 100.0));
        }
        _ => { eprintln!("usage: go1-low core-stand | probe | wiggle <joint 0..11> <rad> | core-swing <joint 0..11> <rad>"); std::process::exit(2) }
    }
}
