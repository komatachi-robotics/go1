//! go1-core: the real-time joint loop. Runs on the robot's Pi (PREEMPT_RT kernel).
//!
//! Every tick (500 Hz): take the newest motor state and the newest policy target, pass them
//! through the safety layer, send the motor command, send the state to the policy.
//! One thread, no locks, no allocation in the loop, absolute-time sleep.
//!
//! Unitree's Legged_sport must be stopped first: two controllers on one set of motors fight.
//!
//! Environment: GO1_MCU (192.168.123.10:8007), GO1_CORE_LISTEN (0.0.0.0:8010), GO1_CORE_HZ (500),
//!              GO1_CORE_RT (1: FIFO priority 80 + memory lock), GO1_CORE_CPU (pin to this CPU).

use go1_core::Safety;
use go1_proto::core::{CoreState, Targets, CORE_PORT, SUBSCRIBE_MAGIC};
use go1_proto::low::LowState;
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

fn main() {
    let env = |k: &str, d: &str| std::env::var(k).unwrap_or_else(|_| d.to_string());
    let hz: u64 = env("GO1_CORE_HZ", "500").parse().expect("GO1_CORE_HZ");
    let period_ns = 1_000_000_000 / hz;
    let target = env("GO1_MCU", "192.168.123.10:8007");
    let listen = env("GO1_CORE_LISTEN", &format!("127.0.0.1:{CORE_PORT}"));
    go1_proto::lockout::simulation(&[&target, &listen]);
    let mcu = UdpSocket::bind("127.0.0.1:0").expect("bind");
    mcu.connect(target).expect("connect");
    mcu.set_nonblocking(true).unwrap();
    let api = UdpSocket::bind(listen).expect("bind listen");
    api.set_nonblocking(true).unwrap();

    let rt = if env("GO1_CORE_RT", "1") == "1" { realtime(env("GO1_CORE_CPU", "").parse().ok()) } else { "off".into() };
    eprintln!("go1-core: {hz} Hz, real-time: {rt}");

    let mut safety = Safety::new(hz as f32);
    let mut buf = [0u8; 2048];
    let mut state: Option<LowState> = None;
    let mut state_tick = 0u64;
    let mut targets: Option<Targets> = None;
    let mut target_tick = 0u64;
    let mut client: Option<(SocketAddr, u64)> = None;
    let state_timeout = hz / 20; // 50 ms
    let client_timeout = hz; // 1 s

    #[cfg(target_os = "linux")]
    let base = unsafe { let mut ts: libc::timespec = std::mem::zeroed(); libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts); ts };
    #[cfg(not(target_os = "linux"))]
    let base = ();
    let start = Instant::now();
    let (mut late, mut worst_ns, mut rx, mut last_report, mut sum_ns) = (0u64, 0u64, 0u64, 0u64, 0u64);

    let mut tick = 0u64;
    loop {
        tick += 1;
        sleep_until(start, tick * period_ns, &base);
        let lateness = (start.elapsed().as_nanos() as u64).saturating_sub(tick * period_ns);
        worst_ns = worst_ns.max(lateness);
        sum_ns += lateness;
        if lateness > 200_000 { late += 1; }

        // Newest motor state (drain the socket; keep only the last packet).
        while let Ok(n) = mcu.recv(&mut buf) {
            if let Some(s) = LowState::decode(&buf[..n]) {
                state = Some(s);
                state_tick = tick;
                rx += 1;
            }
        }
        // Newest policy target; any valid packet also registers the sender for state packets.
        while let Ok((n, from)) = api.recv_from(&mut buf) {
            if let Some(t) = Targets::decode(&buf[..n]) {
                targets = Some(t);
                target_tick = tick;
                client = Some((from, tick));
            } else if n >= 4 && buf[..4] == SUBSCRIBE_MAGIC {
                client = Some((from, tick));
            }
        }

        let fresh = state.as_ref().filter(|_| tick - state_tick <= state_timeout);
        let age_ms = ((tick - target_tick) * 1000 / hz).min(u32::MAX as u64) as u32;
        let cmd = safety.step(fresh, targets.as_ref().map(|t| (t, age_ms)));
        let _ = mcu.send(&cmd.encode());

        if let (Some((addr, seen)), Some(s)) = (client, state.as_ref()) {
            if tick - seen > client_timeout {
                client = None;
            } else {
                let mut out = CoreState {
                    tick: tick as u32, mode: safety.mode() as u8, fault: safety.fault() as u8, soc: s.soc,
                    last_seq: targets.map_or(0, |t| t.seq), quat: s.quat, gyro: s.gyro, accel: s.accel,
                    q: [0.0; 12], dq: [0.0; 12], tau: [0.0; 12], feet: s.foot_force,
                };
                for (i, m) in s.motors.iter().enumerate() {
                    out.q[i] = m.q;
                    out.dq[i] = m.dq;
                    out.tau[i] = m.tau;
                }
                let _ = api.send_to(&out.encode(), addr);
            }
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
