//! Hardware lockout. No hardware override. Validate before creating sockets.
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
/// Simulation on a Mac shares it with other work. Ask for the class of threads that must answer at once,
/// or a 20 ms policy deadline is missed under load. The robot's Linux programs set real-time priority instead.
#[cfg(target_os = "macos")]
fn prefer() {
    extern "C" { fn pthread_set_qos_class_self_np(class: u32, relative: i32) -> i32; }
    const USER_INTERACTIVE: u32 = 0x21;
    // SAFETY: plain integers; it changes only the calling thread. A refusal leaves the old class.
    unsafe { pthread_set_qos_class_self_np(USER_INTERACTIVE, 0); }
}
#[cfg(not(target_os = "macos"))]
fn prefer() {}

