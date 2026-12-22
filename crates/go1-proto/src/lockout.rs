//! Which addresses a program may use. Validate before creating sockets.
//!
//! Without `--robot` everything is simulation. With `--robot` only `go1-core` reaches the motor board, at one fixed
//! address; all other programs still talk to it on the same computer only.
use std::net::{Ipv4Addr, SocketAddrV4};

fn local(value: &str) -> bool {
    value
        .parse::<SocketAddrV4>()
        .is_ok_and(|a| *a.ip() == Ipv4Addr::LOCALHOST && a.port() != 0)
}

/// Reject unset, malformed, DNS and non-loopback endpoints. A localhost
/// forwarder can still reach hardware, so use an isolated simulation host.
pub fn simulation(endpoints: &[&str]) {
    prefer();
    if std::env::var("GO1_SIM").as_deref() != Ok("1") || !endpoints.iter().all(|s| local(s)) {
        eprintln!("Go1 hardware locked out. Simulation requires GO1_SIM=1 and literal 127.0.0.1 endpoints.");
        std::process::exit(78);
    }
}

/// For programs that also run on the robot. True: `--robot` was given. The endpoints must be local either way.
pub fn local_or_robot(endpoints: &[&str]) -> bool {
    if !std::env::args().any(|a| a == "--robot") {
        simulation(endpoints);
        return false;
    }
    prefer();
    if std::env::var_os("GO1_SIM").is_some() || !endpoints.iter().all(|s| local(s)) {
        eprintln!("Go1 locked out. --robot needs literal 127.0.0.1 endpoints and no GO1_SIM.");
        std::process::exit(78);
    }
    true
}

#[test]
fn literal_loopback_only() {
    assert!(local("127.0.0.1:8007"));
    for addr in [
        "localhost:8007",
        "192.168.123.10:8007",
        "0.0.0.0:8010",
        "127.0.0.1:0",
        "127.0.0.1",
        "[::ffff:192.168.123.10]:8007",
        "",
    ] {
        assert!(!local(addr), "{addr}");
    }
}
/// Simulation on a Mac shares it with other work. Under load the normal class woke a thread up to 38 ms late.
/// This is the real-time class that audio uses: up to 0.5 ms of work every 2 ms.
/// The robot's Linux programs set their own real-time priority.
#[cfg(target_os = "macos")]
fn prefer() {
    #[repr(C)]
    struct Timebase { numer: u32, denom: u32 }
    extern "C" {
        fn mach_timebase_info(t: *mut Timebase) -> i32;
        fn mach_thread_self() -> u32;
        fn thread_policy_set(thread: u32, flavor: u32, policy: *const u32, count: u32) -> i32;
    }
    const TIME_CONSTRAINT: u32 = 2;
    // SAFETY: plain integers in the layout of thread_time_constraint_policy; only the calling thread changes.
    // A refusal leaves the old class.
    unsafe {
        let mut t = Timebase { numer: 1, denom: 1 };
        mach_timebase_info(&mut t);
        let us = |n: u64| (n * 1000 * u64::from(t.denom) / u64::from(t.numer.max(1))) as u32;
        let policy = [us(2000), us(500), us(1000), 1];
        thread_policy_set(mach_thread_self(), TIME_CONSTRAINT, policy.as_ptr(), 4);
    }
}
#[cfg(not(target_os = "macos"))]
fn prefer() {}

