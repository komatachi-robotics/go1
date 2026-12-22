//! Optional simulation diagnostics. No commands, subscriptions or control authority.
use go1_proto::low::LowState;
use std::io::Write;
use std::net::{SocketAddrV4, UdpSocket};
use std::time::{Duration, Instant};

const PERIOD: Duration = Duration::from_millis(200);

pub struct Monitor {
    socket: UdpSocket,
    next: Instant,
    consecutive: u8,
}

impl Monitor {
    pub fn configured() -> Option<Self> {
        let endpoint = std::env::var("GO1_SIM_BMS").ok()?;
        go1_proto::lockout::simulation(&[&endpoint]);
        let addr: SocketAddrV4 = endpoint.parse().expect("GO1_SIM_BMS");
        let socket = UdpSocket::bind("127.0.0.1:0").expect("simulation battery socket");
        socket
            .connect(addr)
            .expect("simulation battery destination");
        socket
            .set_nonblocking(true)
            .expect("nonblocking diagnostics");
        Some(Self {
            socket,
            next: Instant::now() + PERIOD,
            consecutive: 0,
        })
    }

    pub fn update(&mut self, now: Instant, fresh: Option<&LowState>) {
        if fresh.is_none() {
            self.consecutive = 0;
        }
        if now < self.next {
            return;
        }
        if now.duration_since(self.next) >= PERIOD {
            self.consecutive = 0;
        }
        self.next = now + PERIOD;
        let Some((s, mv)) = fresh.and_then(|s| Some((s, s.battery.pack_mv()?))) else {
            self.consecutive = 0;
            let _ = self
                .socket
                .send(br#"{"simulation":true,"status":"unknown","soc":null}"#);
            return;
        };
        let b = &s.battery;
        let status = if b.soc > 25 {
            self.consecutive = 0;
            "above_threshold"
        } else {
            self.consecutive = self.consecutive.saturating_add(1);
            if self.consecutive >= 3 {
                "low"
            } else {
                "low_unconfirmed"
            }
        };
        // Bounded stack buffer. Drop a diagnostic on backpressure.
        let mut buf = [0u8; 384];
        let mut out = &mut buf[..];
        if write!(
            out,
            concat!(
                r#"{{"simulation":true,"tick":{},"status":"{}","soc":{},"pack_mv":{},"#,
                r#""current_ma":{},"cycles":{},"temps_c":{:?},"cell_mv":{:?},"#,
                r#""bms_status":{},"version":{:?}}}"#
            ),
            s.tick,
            status,
            b.soc,
            mv,
            b.current_ma,
            b.cycles,
            b.temps_c,
            b.cells().unwrap_or_default(),
            b.status,
            b.version
        )
        .is_ok()
        {
            let len = 384 - out.len();
            let _ = self.socket.send(&buf[..len]);
        }
    }
}
