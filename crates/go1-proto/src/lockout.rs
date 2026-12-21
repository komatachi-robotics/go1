//! Incident lockout. No hardware override. Validate before creating sockets.
use std::net::{Ipv4Addr, SocketAddrV4};

fn local(value: &str) -> bool {
    value
        .parse::<SocketAddrV4>()
        .is_ok_and(|a| *a.ip() == Ipv4Addr::LOCALHOST && a.port() != 0)
}

/// Reject unset, malformed, DNS and non-loopback endpoints. A localhost
/// forwarder can still reach hardware, so use an isolated simulation host.
pub fn simulation(endpoints: &[&str]) {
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
