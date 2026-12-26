//! go1ctl: command-line client for the go1d HTTP API.
//!
//!   go1ctl state | battery | stand | stop | lie-down | get-up | passive
//!   go1ctl move <vx> <vy> <yaw> <seconds> [stop=off]      stop=off: no obstacle stop
//!   go1ctl goto <x m> <y m> [speed m/s] [marker=<number> [search=on]] | return      go to a point, or to the marker near it; go back the same way
//!   go1ctl jump <height m> [length m]
//!   go1ctl trick bow|sit|wiggle|look_around|dance
//!   go1ctl light auto|off|<rrggbb> | sound ready|warn|fault|low|horn
//!   go1ctl camera <name> <file.jpg>
//!
//! --robot: go1d drives the real robot. From another computer use an SSH tunnel to its port 8000.
//! Environment: GO1_API (default 127.0.0.1:8000), GO1_API_TOKEN.

use serde_json::{json, Value};
use std::io::{Read, Write};
use std::net::TcpStream;
use std::time::Duration;

fn request(method: &str, path: &str, body: Option<&Value>) -> Result<(u16, Vec<u8>), String> {
    let host = std::env::var("GO1_API").unwrap_or_else(|_| "127.0.0.1:8000".into());
    go1_proto::lockout::local_or_robot(&[&host]);
    let token = std::env::var("GO1_API_TOKEN").unwrap_or_default();
    let addr = host.parse().map_err(|_| format!("GO1_API must be ip:port, got {host}"))?;
    let mut s = TcpStream::connect_timeout(&addr, Duration::from_secs(3)).map_err(|e| format!("cannot reach go1d at {host}: {e}"))?;
    s.set_read_timeout(Some(Duration::from_secs(8))).ok();
    let payload = body.map(|b| b.to_string()).unwrap_or_default();
    let mut head = format!("{method} {path} HTTP/1.0\r\nHost: {host}\r\nContent-Length: {}\r\n", payload.len());
    if !token.is_empty() {
        head.push_str(&format!("Authorization: Bearer {token}\r\n"));
    }
    write!(s, "{head}\r\n{payload}").map_err(|e| e.to_string())?;
    let mut buf = Vec::new();
    s.read_to_end(&mut buf).map_err(|e| e.to_string())?;
    let split = buf.windows(4).position(|w| w == b"\r\n\r\n").ok_or("bad response")?;
    let status = std::str::from_utf8(&buf[..split]).ok().and_then(|h| h.split_whitespace().nth(1)).and_then(|c| c.parse().ok()).ok_or("bad status line")?;
    Ok((status, buf[split + 4..].to_vec()))
}

fn run() -> Result<(), String> {
    let args: Vec<String> = std::env::args().skip(1).filter(|a| a != "--robot").collect();
    let a: Vec<&str> = args.iter().map(String::as_str).collect();
    let (status, body) = match a.as_slice() {
        ["state"] => request("GET", "/state", None)?,
        ["battery"] => {
            let (st, b) = request("GET", "/state", None)?;
            let v: Value = serde_json::from_slice(&b).map_err(|e| e.to_string())?;
            println!("{}", v.get("battery").cloned().unwrap_or(v));
            return if st == 200 { Ok(()) } else { Err(format!("http {st}")) };
        }
        ["stand"] => request("POST", "/stand", None)?,
        ["stop"] => request("POST", "/stop", None)?,
        ["goto", x, y, opts @ ..] if opts.len() < 4 => {
            let n = |s: &str| s.parse::<f64>().map_err(|_| format!("not a number: {s}"));
            let mut b = json!({ "x": n(x)?, "y": n(y)? });
            for o in opts {
                if *o == "search=on" { b["search"] = json!(true); continue; }
                match o.strip_prefix("marker=") {
                    Some(m) => b["marker"] = json!(m.parse::<u8>().map_err(|_| format!("not a marker number: {m}"))?),
                    None => b["speed"] = json!(n(o)?),
                }
            }
            request("POST", "/goto", Some(&b))?
        }
        ["return"] => request("POST", "/return", None)?,
        ["get-up"] => request("POST", "/get_up", None)?,
        ["lie-down"] => request("POST", "/lie_down", None)?,
        ["light", c] => request("POST", "/light", Some(&json!({ "color": c })))?,
        ["sound", n] => request("POST", "/sound", Some(&json!({ "name": n })))?,
        ["passive"] => request("POST", "/passive", None)?,
        ["move", vx, vy, yaw, d, opts @ ..] => {
            // Options: gait=1|2|3|4  foot=<m>  height=<m>  (relative to Unitree's defaults)
            let n = |x: &str| x.parse::<f64>().map_err(|_| format!("not a number: {x}"));
            let mut body = json!({ "vx": n(vx)?, "vy": n(vy)?, "yaw": n(yaw)?, "duration": n(d)? });
            for o in opts {
                if *o == "stop=off" { body["obstacle_stop"] = json!(false); continue; }
                let (k, v) = o.split_once('=').ok_or(format!("option must be key=value: {o}"))?;
                let key = match k { "gait" => "gait", "foot" => "foot_raise", "height" => "body_height", _ => return Err(format!("unknown option: {k}")) };
                // gait: a number (sport backend) or a name such as pronk (policy backend)
                body[key] = if key == "gait" && v.parse::<f64>().is_err() { json!(v) } else { json!(n(v)?) };
            }
            request("POST", "/move", Some(&body))?
        }
        ["jump", h, l @ ..] if l.len() < 2 => {
            let n = |x: &str| x.parse::<f64>().map_err(|_| format!("not a number: {x}"));
            let body = json!({ "height": n(h)?, "length": l.first().map_or(Ok(0.0), |x| n(x))? });
            request("POST", "/jump", Some(&body))?
        }
        ["trick", name] => request("POST", "/trick", Some(&json!({ "name": name })))?,
        ["camera", name, file] => {
            let (st, b) = request("GET", &format!("/camera/{name}.jpg"), None)?;
            if st != 200 {
                return Err(format!("http {st}: {}", String::from_utf8_lossy(&b)));
            }
            std::fs::write(file, &b).map_err(|e| e.to_string())?;
            println!("{} bytes -> {file}", b.len());
            return Ok(());
        }
        _ => return Err("usage: go1ctl state|battery|stand|stop|lie-down|get-up|passive | move <vx> <vy> <yaw> <s> | goto <x> <y> [speed] [marker=<number> [search=on]] | return | jump <height> [length] | trick <name> | camera <name> <file>".into()),
    };
    println!("{}", String::from_utf8_lossy(&body));
    if status < 300 { Ok(()) } else { Err(format!("http {status}")) }
}

fn main() {
    if let Err(e) = run() {
        eprintln!("go1ctl: {e}");
        std::process::exit(1);
    }
}
