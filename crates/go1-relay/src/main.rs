//! go1-relay: lets a client of the official Unitree SDK control a Go1 Air/Pro.
//!
//! The client sends to this relay instead of the robot. The relay rewrites the CRC of
//! each HighCmd to the "encrypted" form and forwards it. State packets go back unchanged.
//!
//! Usage: go1-relay [listen_addr] [robot_addr]
//!        defaults: 127.0.0.1:8082  192.168.123.161:8082

use std::net::{SocketAddr, UdpSocket};
use std::sync::{Arc, Mutex};

fn main() {
    let mut args = std::env::args().skip(1);
    let listen = args.next().unwrap_or_else(|| "127.0.0.1:8082".into());
    let robot: SocketAddr = args.next().unwrap_or_else(|| "192.168.123.161:8082".into()).parse().expect("robot address");

    go1_proto::lockout::simulation(&[&listen, &robot.to_string()]);
    let front = UdpSocket::bind(&listen).expect("bind listen address");
    let back = UdpSocket::bind("127.0.0.1:0").expect("bind robot-side socket");
    let client: Arc<Mutex<Option<SocketAddr>>> = Arc::new(Mutex::new(None));
    eprintln!("go1-relay: {listen} -> {robot}");

    // Robot -> client.
    {
        let (front, back, client) = (front.try_clone().unwrap(), back.try_clone().unwrap(), client.clone());
        std::thread::spawn(move || {
            let mut buf = [0u8; 4096];
            loop {
                if let Ok((n, _)) = back.recv_from(&mut buf) {
                    if let Some(addr) = *client.lock().unwrap() {
                        let _ = front.send_to(&buf[..n], addr);
                    }
                }
            }
        });
    }

    // Client -> robot.
    let mut buf = [0u8; 4096];
    loop {
        if let Ok((n, from)) = front.recv_from(&mut buf) {
            *client.lock().unwrap() = Some(from);
            go1_proto::fix_high_cmd_crc(&mut buf[..n]);
            let _ = back.send_to(&buf[..n], robot);
        }
    }
}
