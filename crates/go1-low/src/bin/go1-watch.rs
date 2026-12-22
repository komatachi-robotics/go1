//! go1-watch: battery, remote, joints and attitude from the motor board. It cannot move the robot:
//! the only packet it sends is the constant zero-torque, zero-gain command.
//!
//!   go1-watch --robot [seconds]      on the robot (192.168.123.10:8007); 0 seconds = until stopped
//!   go1-watch [seconds]              simulation (GO1_MCU, default 127.0.0.1:8007)
//!   --json                           one JSON object per line instead of text
//!
//! The motors are limp while it runs. Use it only with the robot lying on its belly, and with no other
//! controller running: a standing robot would fall.

use go1_proto::low::{LowCmd, LowState};
use go1_proto::remote::Remote;
use std::net::UdpSocket;
use std::time::{Duration, Instant};

const ROBOT: &str = "192.168.123.10:8007";

/// Energy and charge drawn, by the trapezoidal rule. A gap over 750 ms breaks the interval.
#[derive(Default)]
struct Meter { last: Option<(Instant, f64, f64)>, wh: f64, mah: f64 }
impl Meter {
    fn add(&mut self, now: Instant, watts: f64, ma: f64) {
        if let Some((t, w, m)) = self.last {
            let h = now.duration_since(t).as_secs_f64() / 3600.0;
            if h <= 0.75 / 3600.0 { self.wh += (w + watts) / 2.0 * h; self.mah += (m + ma) / 2.0 * h; }
        }
        self.last = Some((now, watts, ma));
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let has = |f: &str| args.iter().any(|a| a == f);
    let secs: f64 = args.iter().find(|a| !a.starts_with("--")).map_or(0.0, |a| a.parse().expect("seconds"));
    let mcu = if has("--robot") { ROBOT.to_string() } else {
        let m = std::env::var("GO1_MCU").unwrap_or_else(|_| "127.0.0.1:8007".into());
        std::env::set_var("GO1_SIM", "1");
        go1_proto::lockout::simulation(&[&m]);
        m
    };
    let sock = UdpSocket::bind("0.0.0.0:0").expect("bind");
    sock.connect(&mcu).unwrap_or_else(|e| { eprintln!("go1-watch: cannot reach {mcu}: {e}"); std::process::exit(1) });
    sock.set_read_timeout(Some(Duration::from_millis(5))).unwrap();
    let passive = LowCmd::default().encode();
    let (start, mut buf, mut meter) = (Instant::now(), [0u8; 2048], Meter::default());
    let (mut state, mut seen, mut count, mut shown): (Option<LowState>, _, u32, _) = (None, start, 0, start);
    let mut ever = false;
    while secs == 0.0 || start.elapsed().as_secs_f64() < secs {
        let _ = sock.send(&passive);
        while let Ok(n) = sock.recv(&mut buf) {
            let Some(s) = LowState::decode(&buf[..n]) else { continue };
            // A repeated tick is an old reading.
            if state.as_ref().is_some_and(|o| o.tick == s.tick) { break; }
            seen = Instant::now();
            if let Some(mv) = s.battery.pack_mv() {
                let ma = -f64::from(s.battery.current_ma); // positive: drain
                meter.add(seen, f64::from(mv) * ma / 1e6, ma);
            }
            (state, ever, count) = (Some(s), true, count + 1);
            break;
        }
        std::thread::sleep(Duration::from_millis(8));
        if shown.elapsed() < Duration::from_secs(1) { continue; }
        let hz = f64::from(count) / shown.elapsed().as_secs_f64();
        (shown, count) = (Instant::now(), 0);
        match state.as_ref().filter(|_| seen.elapsed() < Duration::from_millis(750)) {
            Some(s) => show(s, &meter, hz, has("--json")),
            None if has("--json") => println!(r#"{{"connected":false}}"#),
            None => println!("no state from {mcu}"),
        }
    }
    std::process::exit(i32::from(!ever));
}

fn show(s: &LowState, m: &Meter, hz: f64, json: bool) {
    let b = &s.battery;
    let remote = Remote::decode(&s.remote);
    let hot = s.motors.iter().map(|m| m.temperature).max().unwrap();
    let q: Vec<String> = s.motors.iter().map(|m| format!("{:.2}", m.q)).collect();
    let cells = b.cells().unwrap_or_default();
    let pack = b.pack_mv();
    if json {
        let or = |v: Option<String>| v.unwrap_or_else(|| "null".into());
        println!(
            r#"{{"connected":true,"hz":{hz:.0},"battery":{{"percent":{},"volts":{},"amps":{:.2},"cells_mv":{cells:?},"temps_c":{:?},"cycles":{},"used_wh":{:.4},"used_mah":{:.2}}},"remote":{},"motor_max_c":{hot},"rpy":[{:.3},{:.3},{:.3}],"joints":[{}]}}"#,
            or(pack.map(|_| b.soc.to_string())), or(pack.map(|v| format!("{:.2}", f64::from(v) / 1000.0))), -f64::from(b.current_ma) / 1000.0,
            b.temps_c, b.cycles, m.wh, m.mah,
            or(remote.map(|r| format!(r#"{{"drive":{:?},"buttons":{},"stop":{}}}"#, r.drive(), r.buttons, r.stop()))),
            s.rpy[0], s.rpy[1], s.rpy[2], q.join(","));
        return;
    }
    match pack {
        Some(v) => println!("battery {:3} %  {:.2} V  {:.2} A  {:.1} W  used {:.3} Wh  cells {cells:?} mV  {:?} C", b.soc, f64::from(v) / 1000.0,
            -f64::from(b.current_ma) / 1000.0, -f64::from(v) * f64::from(b.current_ma) / 1e6, m.wh, b.temps_c),
        None => println!("battery: reading not plausible (soc {}, cells {:?})", b.soc, b.cell_mv),
    }
    println!("  {hz:.0} Hz  motors max {hot} C  roll {:.2} pitch {:.2}  joints [{}]  remote {}", s.rpy[0], s.rpy[1], q.join(" "),
        remote.map_or("off".into(), |r| format!("drive {:?}{}", r.drive(), if r.stop() { " STOP" } else { "" })));
}
