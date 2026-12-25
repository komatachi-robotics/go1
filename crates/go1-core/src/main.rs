//! go1-core: the real-time joint loop. Runs on the robot's Pi (PREEMPT_RT kernel).
//!
//! Every tick (500 Hz): take the newest motor state and the newest policy target, pass them
//! through the safety layer, send the motor command, send the state to the policy.
//! One thread, no locks, no allocation in the loop, absolute-time sleep.
//!
//! Unitree's Legged_sport must be stopped first: two controllers on one set of motors fight.
//!
//!   go1-core                      simulation: GO1_SIM=1 and local addresses only
//!   go1-core --robot [--gentle]   the real motors, on the robot's Pi only
//!
//! It prints one line at the start. Motion needs the same line on standard input; any further input or its end
//! takes the permission back. --gentle is for first tests on a stand: 0.5 rad/s and 5 N.m.
//!
//! Environment: GO1_MCU (simulation only), GO1_CORE_LISTEN (0.0.0.0:8010), GO1_CORE_HZ (500),
//!              GO1_CORE_RT (1: FIFO priority 80 + memory lock), GO1_CORE_CPU (pin to this CPU),
//!              GO1_CORE_ARM_S (5: stop if no target arrives this long after the core is ready).

mod battery;
mod permit;

use go1_core::{battery_ready, Fault, Safety, TARGET_TIMEOUT_MS};
use go1_proto::core::{CoreMode, CoreState, Targets, CORE_PORT, RECOVER_MAGIC, RELEASE_MAGIC, STOP_MAGIC, SUBSCRIBE_MAGIC};
use go1_proto::low::{LowCmd, LowState};
use go1_proto::remote::{Remote, Watch};
use std::net::{SocketAddr, UdpSocket};
use std::time::{Duration, Instant};

#[cfg(target_os = "linux")]
fn realtime(cpu: Option<usize>) -> String {
    unsafe {
        let lock = libc::mlockall(libc::MCL_CURRENT | libc::MCL_FUTURE);
        let prio = libc::sched_param { sched_priority: 80 };
        let fifo = libc::sched_setscheduler(0, libc::SCHED_FIFO, &prio);
        let mut pin = -1;
        if let Some(c) = cpu {
            let mut set: libc::cpu_set_t = std::mem::zeroed();
            libc::CPU_SET(c, &mut set);
            pin = libc::sched_setaffinity(0, std::mem::size_of::<libc::cpu_set_t>(), &set);
        }
        format!("mlockall {} fifo80 {} pin {}", ok(lock), ok(fifo), if cpu.is_some() { ok(pin) } else { "off" })
    }
}
#[cfg(target_os = "linux")]
fn ok(r: i32) -> &'static str { if r == 0 { "ok" } else { "FAILED" } }
#[cfg(not(target_os = "linux"))]
fn realtime(_: Option<usize>) -> String { "not Linux: no real-time setup".into() }

/// Sleep to an absolute time on the monotonic clock: no drift, and the kernel wakes us on the deadline.
#[cfg(target_os = "linux")]
fn sleep_until(start: Instant, ns: u64, base: &libc::timespec) {
    let _ = start;
    let t = base.tv_sec as u64 * 1_000_000_000 + base.tv_nsec as u64 + ns;
    let ts = libc::timespec { tv_sec: (t / 1_000_000_000) as _, tv_nsec: (t % 1_000_000_000) as _ };
    unsafe { while libc::clock_nanosleep(libc::CLOCK_MONOTONIC, libc::TIMER_ABSTIME, &ts, std::ptr::null_mut()) == libc::EINTR {} }
}
#[cfg(not(target_os = "linux"))]
fn sleep_until(start: Instant, ns: u64, _: &()) {
    let d = Duration::from_nanos(ns);
    if let Some(r) = d.checked_sub(start.elapsed()) { std::thread::sleep(r) }
}

const BOARD: &str = "192.168.123.10:8007";

/// The real motors need the robot's own Linux computer, and no second controller.
fn on_robot() -> Result<(), String> {
    if !cfg!(all(target_os = "linux", target_arch = "aarch64")) { return Err("--robot runs on the robot's Pi only".into()); }
    // Any doubt is a no: a list that cannot be read may hide the other controller.
    for entry in std::fs::read_dir("/proc").map_err(|e| format!("/proc: {e}"))?.flatten() {
        let args = std::fs::read(entry.path().join("cmdline")).unwrap_or_default();
        let args = String::from_utf8_lossy(&args).replace('\0', " ");
        if args.contains("Legged_sport") || args.contains("keep_sport_alive") {
            return Err(format!("Unitree's controller runs (process {}): stop it first", entry.file_name().to_string_lossy()));
        }
    }
    Ok(())
}

fn main() {
    let env = |k: &str, d: &str| std::env::var(k).unwrap_or_else(|_| d.to_string());
    let hz: u64 = env("GO1_CORE_HZ", "500").parse().expect("GO1_CORE_HZ");
    assert_eq!(hz, 500, "only the tested 500 Hz simulation rate is supported");
    let period_ns = 1_000_000_000 / hz;
    let target = env("GO1_MCU", "192.168.123.10:8007");
    let listen = env("GO1_CORE_LISTEN", &format!("127.0.0.1:{CORE_PORT}"));
    let gentle = std::env::args().any(|a| a == "--gentle");
    let robot = std::env::args().any(|a| a == "--robot");
    if robot {
        go1_proto::lockout::local_or_robot(&[&listen]);
        if let Err(why) = on_robot() {
            eprintln!("go1-core: locked out: {why}");
            std::process::exit(78);
        }
    } else {
        go1_proto::lockout::simulation(&[&target, &listen]);
    }
    let mcu = UdpSocket::bind(if robot { "0.0.0.0:0" } else { "127.0.0.1:0" }).expect("bind");
    mcu.connect(if robot { BOARD.to_string() } else { target }).expect("connect");
    mcu.set_nonblocking(true).unwrap();
    let api = UdpSocket::bind(listen).expect("bind listen");
    api.set_nonblocking(true).unwrap();

    let arm = Duration::from_secs(env("GO1_CORE_ARM_S", "5").parse().expect("GO1_CORE_ARM_S"));

    let mut battery = if robot { None } else { battery::Monitor::configured() };
    permit::start(if robot { "ROBOT" } else { "SIM" });
    let rt = if env("GO1_CORE_RT", "1") == "1" { realtime(env("GO1_CORE_CPU", "").parse().ok()) } else { "off".into() };
    eprintln!("go1-core: {hz} Hz, real-time: {rt}");

    let mut safety = if gentle { Safety::gentle(hz as f32) } else { Safety::new(hz as f32) };
    eprintln!("go1-core: {}{}", if robot { "REAL MOTORS" } else { "simulation" }, if gentle { ", gentle" } else { "" });
    let mut buf = [0u8; 2048];
    let (mut watch, mut remote) = (Watch::new(Instant::now()), None);
    let mut state: Option<LowState> = None;
    let mut last_state = Instant::now();
    let mut steady_since = last_state;
    let mut last_loop = last_state;
    let mut armed_since = None;
    let mut targets: Option<Targets> = None;
    let mut next_seq = 1u32;
    let mut last_target = Instant::now();
    let mut client: Option<(SocketAddr, u64)> = None;
    let state_timeout = Duration::from_millis(50);
    let client_timeout = hz; // 1 s

    #[cfg(target_os = "linux")]
    let base = unsafe { let mut ts: libc::timespec = std::mem::zeroed(); libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts); ts };
    #[cfg(not(target_os = "linux"))]
    let base = ();
    let start = Instant::now();
    let (mut late, mut worst_ns, mut rx, mut last_report, mut sum_ns) = (0u64, 0u64, 0u64, 0u64, 0u64);

    // Passive and latched fault outputs are constant. Keep the full
    // safety step on every tick, including transitions into a fault.
    let passive = LowCmd::default().encode();
    let brake = go1_core::brake().encode();
    let mut tick = 0u64;
    loop {
        tick += 1;
        sleep_until(start, tick * period_ns, &base);
        let lateness = (start.elapsed().as_nanos() as u64).saturating_sub(tick * period_ns);
        worst_ns = worst_ns.max(lateness);
        sum_ns += lateness;
        if lateness > 200_000 { late += 1; }

        // Check real elapsed time BEFORE reading queued packets. A backlog must
        // never hide a lost stream or a controller stall.
        let now = Instant::now();
        if now.duration_since(last_loop) > state_timeout && armed_since.is_some() {
            safety.trip(Fault::LoopStall);
        }
        last_loop = now;
        if now.duration_since(last_state) > state_timeout {
            steady_since = now;
            if armed_since.is_some() { safety.trip(Fault::StateLost); }
        }
        if targets.is_some() && now.duration_since(last_target) > Duration::from_millis(TARGET_TIMEOUT_MS.into()) {
            safety.trip(Fault::TargetLost);
        }

        // Bound work per tick and validate each frame, including intermediate
        // samples that would otherwise be hidden by a newer healthy sample.
        for _ in 0..32 {
            let Ok(n) = mcu.recv(&mut buf) else { break };
            let Some(s) = LowState::decode(&buf[..n]) else {
                safety.trip(Fault::InvalidState);
                break;
            };
            // Even a repeated tick can carry a new fault. Never refresh freshness on duplicates.
            if let Some(fault) = safety.state_fault(&s) {
                let fallen = safety.fault() == Fault::Tilt;
                safety.trip(fault);
                // Keep watching a fallen robot: it may get up later.
                if !(fallen && fault == Fault::Tilt) { break; }
            }
            // The handheld remote has priority over the network. It arrives with the motor state.
            if Remote::decode(&s.remote).is_some_and(|r| r.stop()) { safety.trip(Fault::Remote); break; }
            if targets.is_none() && !battery_ready(&s, false) {
                steady_since = now;
                if armed_since.is_some() { safety.trip(Fault::Battery); }
            }
            if targets.is_none() && !safety.rising() && !safety.start_ok(&s) {
                steady_since = now;
                if armed_since.is_some() { safety.trip(Fault::StartupPose); }
            }
            if let Some(old) = &state {
                let delta = s.tick.wrapping_sub(old.tick);
                if delta == 0 { continue; } // duplicate cannot refresh the watchdog
                if delta >= 1 << 31 { safety.trip(Fault::Replay); break; }
            } else {
                steady_since = now;
            }
            remote = watch.check(&s.remote, now);
            state = Some(s);
            last_state = now;
            rx += 1;
        }
        let fresh = state.as_ref().filter(|_| now.duration_since(last_state) <= state_timeout);
        if permit::open() && fresh.is_some_and(|s| battery_ready(s, false)) && now.duration_since(steady_since) >= Duration::from_millis(250) {
            armed_since.get_or_insert(now);
        }
        if armed_since.is_some() && !permit::open() { safety.trip(Fault::Disarmed); }
        if targets.is_none() && armed_since.is_some_and(|t| now.duration_since(t) > arm) {
            safety.trip(Fault::Disarmed);
        }
        for _ in 0..32 {
            let Ok((n, from)) = api.recv_from(&mut buf) else { break };
            if buf[..n] == STOP_MAGIC {
                safety.trip(Fault::Disarmed);
                break;
            }
            if client.is_some_and(|(owner, _)| owner != from) {
                safety.trip(Fault::Conflict);
                break;
            }
            if buf[..n] == SUBSCRIBE_MAGIC {
                client = Some((from, tick));
                continue;
            }
            if buf[..n] == RECOVER_MAGIC {
                if permit::open() && fresh.is_some_and(|s| safety.recover(s)) {
                    targets = None;
                    armed_since = Some(now);
                }
                continue;
            }
            if buf[..n] == RELEASE_MAGIC {
                if fresh.is_some_and(|s| safety.release(s)) {
                    // Limp legs settle a little. Ready again once the robot lies still.
                    (targets, armed_since, steady_since) = (None, None, now);
                }
                continue;
            }
            let Some(t) = Targets::decode(&buf[..n]) else {
                safety.trip(Fault::BadTarget);
                break;
            };
            if targets.is_none() && fresh.is_some_and(|s| !battery_ready(s, false)) {
                safety.trip(Fault::Battery);
                break;
            }
            if fresh.is_some_and(|s| !safety.start_ok(s)) && targets.is_none() && !safety.rising() {
                safety.trip(Fault::StartupPose);
                break;
            }
            if client.is_none() || armed_since.is_none() || !permit::open() {
                safety.trip(Fault::Disarmed);
                break;
            }
            if t.seq != next_seq {
                safety.trip(Fault::Replay);
                break;
            }
            if !t.is_finite() { safety.trip(Fault::BadTarget); break; }
            next_seq = t.seq.wrapping_add(1);
            targets = Some(t);
            last_target = now;
            client = Some((from, tick));
        }
        let age_ms = last_target.elapsed().as_millis().min(u32::MAX as u128) as u32;
        let cmd = safety.step(fresh, targets.as_ref().map(|t| (t, age_ms)));
        let encoded;
        let packet = match safety.mode() {
            CoreMode::Passive if cmd == LowCmd::default() => &passive,
            CoreMode::Fault if cmd == go1_core::brake() => &brake,
            _ => {
                encoded = cmd.encode();
                &encoded
            }
        };
        let _ = mcu.send(packet);

        if let (Some((addr, seen)), Some(s)) = (client, state.as_ref()) {
            if tick - seen > client_timeout {
                // Keep the original owner for this process lifetime.
                if safety.mode() == CoreMode::Active { safety.trip(Fault::Conflict); }
            } else {
                let mut out = CoreState {
                    tick: tick as u32, mode: safety.mode() as u8, fault: safety.fault() as u8,
                    soc: fresh.filter(|s| safety.mode() != CoreMode::Fault && s.battery.pack_mv().is_some())
                        .map_or(0, |s| s.battery.soc),
                    last_seq: targets.map_or(0, |t| t.seq), quat: s.quat, gyro: s.gyro, accel: s.accel,
                    q: [0.0; 12], dq: [0.0; 12], tau: [0.0; 12], feet: s.foot_force, hottest: s.motors.iter().map(|m| m.temperature).max().unwrap_or(0), remote: fresh.and(remote),
                };
                for (i, m) in s.motors.iter().enumerate() {
                    out.q[i] = m.q;
                    out.dq[i] = m.dq;
                    out.tau[i] = m.tau;
                }
                let _ = api.send_to(&out.encode(), addr);
            }
        }

        if let Some(monitor) = &mut battery {
            let valid = fresh.filter(|_| safety.fault() == Fault::None);
            monitor.update(now, valid);
        }

        if tick - last_report >= hz * 5 {
            let n = tick - last_report;
            eprintln!(
                "go1-core: mode {:?} fault {:?} | state {:.0} Hz | wake-up late: mean {:.0} us, worst {:.0} us, over 200 us: {} of {}",
                safety.mode(), safety.fault(), rx as f64 / 5.0, sum_ns as f64 / n as f64 / 1e3, worst_ns as f64 / 1e3, late, n
            );
            (late, worst_ns, rx, sum_ns, last_report) = (0, 0, 0, 0, tick);
        }
    }
}
