//! go1-body: gives an AI agent a body. MCP server (Streamable HTTP, one JSON answer per request) in front of go1d.
//!
//! The agent thinks somewhere else and slowly. Here are only short, bounded skills. Balance, walking, the way around
//! obstacles and all limits stay in go1-core, go1-policy and go1d on the robot, and work without the agent.
//!
//! A skill starts and returns after at most WAIT_S with what happened so far, so the agent can speak meanwhile, look
//! again, or stop. `wait` continues to watch. A new skill replaces the old one. `stop` works at any time.
//!
//! Environment: GO1_BODY_LISTEN (127.0.0.1:8020), GO1_BODY_KEY (at least 32 characters, required),
//! GO1_API (go1d, 127.0.0.1:8000), GO1_API_TOKEN, GO1_BODY_MOVE (0: look and feel only).

use base64::Engine;
use serde_json::{json, Value};
use std::io::{Read, Write};
use std::net::TcpStream;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant};

/// Longest answer time of a skill, s.
const WAIT_S: f32 = 8.;
/// Farthest target of one order, m.
const FAR: f32 = 15.;
const TURN_RATE: f32 = 0.6;

struct Body {
    api: String,
    token: String,
    may_move: bool,
    /// Counts orders. A waiting skill ends when a newer one starts.
    order: AtomicU64,
}

type Answer = Result<Value, String>;

fn text(v: impl ToString) -> Value { json!([{ "type": "text", "text": v.to_string() }]) }

fn tools(may_move: bool) -> Value {
    let none = json!({ "type": "object", "properties": {} });
    let metres = |d: &str| json!({ "type": "number", "minimum": -FAR, "maximum": FAR, "description": d });
    let mut list = vec![
        json!({ "name": "feel", "description": "Your body now: posture, battery, faults, position (metres, start of the walk is 0,0), what the current order does, distance to the next obstacle.", "inputSchema": none }),
        json!({ "name": "look", "description": "Look through one of your cameras. face looks ahead, chin at the ground in front, left and right to the sides, belly down. Fisheye: things look smaller and farther than they are.",
            "inputSchema": { "type": "object", "properties": { "camera": { "type": "string", "enum": ["face", "chin", "left", "right", "belly"] } } } }),
        json!({ "name": "stop", "description": "Stop walking now and stand still. Always allowed.", "inputSchema": none }),
        json!({ "name": "wait", "description": "Watch the current order for up to 8 seconds and get the result.", "inputSchema": none }),
        json!({ "name": "lights", "description": "Colour of your face lights.", "inputSchema": { "type": "object", "required": ["color"], "properties": { "color": { "type": "string", "description": "rrggbb, off, or auto" } } } }),
    ];
    if may_move {
        list.extend([
            json!({ "name": "stand_up", "description": "Stand up from lying. Needed before walking.", "inputSchema": none }),
            json!({ "name": "lie_down", "description": "Lie down slowly.", "inputSchema": none }),
            json!({ "name": "turn", "description": "Turn on the spot.", "inputSchema": { "type": "object", "required": ["degrees"], "properties": { "degrees": { "type": "number", "minimum": -180, "maximum": 180, "description": "positive is left" } } } }),
            json!({ "name": "walk", "description": "Walk to a point relative to where you stand and look now. You find a way around obstacles by yourself. Returns after at most 8 seconds; then use wait.",
                "inputSchema": { "type": "object", "required": ["forward"], "properties": { "forward": metres("metres ahead, negative is behind"), "left": metres("metres to the left, negative is right") } } }),
            json!({ "name": "go_to", "description": "Walk to a position from feel (x, y in metres).", "inputSchema": { "type": "object", "required": ["x", "y"], "properties": { "x": { "type": "number" }, "y": { "type": "number" } } } }),
            json!({ "name": "come_back", "description": "Walk back to the start on the way you came.", "inputSchema": none }),
        ]);
    }
    json!({ "tools": list })
}

/// Point in the world from metres ahead and to the left.
fn target(pose: &Value, forward: f32, left: f32) -> Option<[f32; 2]> {
    let v = |k: &str| pose.get(k)?.as_f64().map(|v| v as f32);
    let (s, c) = v("yaw_deg")?.to_radians().sin_cos();
    Some([v("x")? + forward * c - left * s, v("y")? + forward * s + left * c])
}

fn number(args: &Value, key: &str, limit: f32) -> Result<f32, String> {
    let v = args.get(key).and_then(Value::as_f64).ok_or(format!("{key} must be a number"))? as f32;
    if v.is_finite() && v.abs() <= limit { Ok(v) } else { Err(format!("{key} must be within {limit}")) }
}

/// Turn left, degrees, between two yaw readings.
fn turned(from: f32, to: f32) -> f32 { (to - from + 180.).rem_euclid(360.) - 180. }

impl Body {
    fn http(&self, method: &str, path: &str, body: &str) -> Result<Vec<u8>, String> {
        let addr = self.api.parse().map_err(|_| "GO1_API must be ip:port")?;
        let mut s = TcpStream::connect_timeout(&addr, Duration::from_secs(1)).map_err(|_| "My body does not answer: the robot's controller is not running.")?;
        s.set_read_timeout(Some(Duration::from_secs(5))).ok();
        let auth = if self.token.is_empty() { String::new() } else { format!("Authorization: Bearer {}\r\n", self.token) };
        write!(s, "{method} {path} HTTP/1.0\r\nContent-Length: {}\r\n{auth}\r\n{body}", body.len()).map_err(|e| e.to_string())?;
        let mut b = Vec::new();
        s.read_to_end(&mut b).map_err(|e| e.to_string())?;
        let cut = b.windows(4).position(|w| w == b"\r\n\r\n").ok_or("bad answer from go1d")?;
        let code: u16 = String::from_utf8_lossy(&b[..cut]).split_whitespace().nth(1).and_then(|c| c.parse().ok()).ok_or("bad answer from go1d")?;
        let rest = b.split_off(cut + 4);
        if code < 300 { return Ok(rest); }
        let why = serde_json::from_slice::<Value>(&rest).ok().and_then(|v| v["error"].as_str().map(str::to_string));
        Err(why.unwrap_or(format!("go1d refused with code {code}")))
    }

    fn state(&self) -> Result<Value, String> { serde_json::from_slice(&self.http("GET", "/state", "")?).map_err(|e| e.to_string()) }
    fn post(&self, path: &str, body: Value) -> Result<(), String> { self.http("POST", path, &body.to_string()).map(|_| ()) }

    /// What the agent needs to know, without the numbers it does not need.
    fn feel(&self) -> Answer {
        let s = self.state()?;
        let m = &s["mission"];
        Ok(json!({ "connected": s["connected"], "posture": s["phase"], "fault": s["fault"], "battery_percent": s["battery"]["percent"],
            "position": { "x": s["pose"]["x"], "y": s["pose"]["y"], "heading_deg": s["pose"]["yaw_deg"] },
            "order": m["state"], "metres_left": m["left_m"], "way_blocked": m["blocked"], "next_obstacle_m": m["obstacle_m"], "sees_ground": m["sees"],
            "may_move": self.may_move && s["motors_allowed"] != false, "fix_before_standing_up": s["before_start"] }))
    }

    /// Look at the state until `done` gives a result, a newer order comes, or WAIT_S is over.
    fn watch(&self, mine: u64, done: impl Fn(&Value) -> Option<&'static str>) -> Answer {
        let end = Instant::now() + Duration::from_secs_f32(WAIT_S);
        let mut said = "still going; use wait";
        while Instant::now() < end {
            std::thread::sleep(Duration::from_millis(100));
            let s = self.state()?;
            if self.order.load(Ordering::SeqCst) != mine { said = "replaced by a newer order"; break; }
            if s["phase"] == "stopped" { said = "my motors stopped, see fault"; break; }
            if s["connected"] == false { said = "lost contact to my motors"; break; }
            if let Some(r) = done(&s) { said = r; break; }
        }
        let mut v = self.feel()?;
        v["result"] = json!(said);
        Ok(v)
    }

    fn mission(s: &Value) -> Option<&'static str> {
        match s["mission"]["state"].as_str()? {
            "arrived" => Some("arrived"),
            "going" | "returning" => None,
            "stuck" => Some("I found no way and stopped"),
            "blind" => Some("I do not see the ground and stopped"),
            "cancelled" => Some("cancelled"),
            "none" => Some("no order is active"),
            _ => Some("the walk ended, see order"),
        }
    }

    fn call(&self, name: &str, args: &Value) -> Answer {
        let moves = ["stand_up", "lie_down", "turn", "walk", "go_to", "come_back"];
        if moves.contains(&name) && !self.may_move { return Err("Moving is switched off on this robot.".into()); }
        // Watching and looking replace nothing.
        let mine = if name == "stop" || moves.contains(&name) { self.order.fetch_add(1, Ordering::SeqCst) + 1 } else { self.order.load(Ordering::SeqCst) };
        match name {
            "feel" => self.feel().map(text),
            "look" => {
                let camera = args["camera"].as_str().unwrap_or("face");
                if !["face", "chin", "left", "right", "belly", "sim"].contains(&camera) { return Err("unknown camera".into()); }
                let jpg = self.http("GET", &format!("/camera/{camera}.jpg"), "")?;
                if !jpg.starts_with(&[0xff, 0xd8]) { return Err("this camera gave no picture".into()); }
                Ok(json!([{ "type": "image", "mimeType": "image/jpeg", "data": base64::engine::general_purpose::STANDARD.encode(jpg) }, { "type": "text", "text": format!("Camera {camera}, now.") }]))
            }
            "stop" => { self.post("/stop", json!({}))?; self.feel().map(text) }
            "wait" => self.watch(mine, Self::mission).map(text),
            "lights" => { self.post("/light", json!({ "color": args["color"] }))?; Ok(text("done")) }
            "stand_up" => { self.post("/stand", json!({}))?; self.watch(mine, |s| (s["phase"] == "standing").then_some("standing")).map(text) }
            "lie_down" => { self.post("/lie_down", json!({}))?; self.watch(mine, |s| matches!(s["phase"].as_str(), Some("lying" | "passive")).then_some("lying")).map(text) }
            "turn" => {
                let want = number(args, "degrees", 180.)?;
                self.turn(mine, want).map(text)
            }
            "walk" | "go_to" => {
                let [x, y] = if name == "walk" {
                    let left = if args.get("left").is_some_and(|v| !v.is_null()) { number(args, "left", FAR)? } else { 0. };
                    target(&self.state()?["pose"], number(args, "forward", FAR)?, left).ok_or("I do not know where I am")?
                } else { [number(args, "x", 1000.)?, number(args, "y", 1000.)?] };
                self.post("/goto", json!({ "x": x, "y": y, "speed": 0.4 }))?;
                self.watch(mine, Self::mission).map(text)
            }
            "come_back" => { self.post("/return", json!({ "speed": 0.4 }))?; self.watch(mine, Self::mission).map(text) }
            _ => Err("unknown tool".into()),
        }
    }

    /// Short turn orders until the angle is reached. If this program dies, the last one ends by itself.
    fn turn(&self, mine: u64, want: f32) -> Answer {
        let yaw = |s: &Value| s["pose"]["yaw_deg"].as_f64().map(|v| v as f32).ok_or("I do not know my heading");
        let mut last = yaw(&self.state()?)?;
        let (mut done, end) = (0f32, Instant::now() + Duration::from_secs_f32(WAIT_S));
        while Instant::now() < end && (want - done).abs() > 4. {
            if self.order.load(Ordering::SeqCst) != mine { break; }
            let rate = ((want - done).to_radians() * 2.).clamp(-TURN_RATE, TURN_RATE);
            self.post("/move", json!({ "yaw": rate, "duration": 0.4 }))?;
            std::thread::sleep(Duration::from_millis(100));
            let now = yaw(&self.state()?)?;
            done += turned(last, now);
            last = now;
        }
        if self.order.load(Ordering::SeqCst) == mine { self.post("/stop", json!({}))?; }
        let mut v = self.feel()?;
        v["result"] = json!(format!("turned {done:.0} of {want:.0} degrees"));
        Ok(v)
    }

    /// One JSON-RPC message. None: a notification, no answer.
    fn rpc(&self, m: &Value) -> Option<Value> {
        let id = m.get("id")?.clone();
        let p = &m["params"];
        let result = match m["method"].as_str().unwrap_or("") {
            "initialize" => json!({ "protocolVersion": p["protocolVersion"].as_str().unwrap_or("2025-06-18"), "capabilities": { "tools": {} },
                "serverInfo": { "name": "go1-body", "version": env!("CARGO_PKG_VERSION") },
                "instructions": "This is your own body, a Unitree Go1 robot dog. Look and feel before you move. Report only what the tools returned." }),
            "ping" => json!({}),
            "tools/list" => tools(self.may_move),
            "tools/call" => match self.call(p["name"].as_str().unwrap_or(""), &p["arguments"]) {
                Ok(content) => json!({ "content": content }),
                Err(e) => json!({ "content": text(e), "isError": true }),
            },
            _ => return Some(json!({ "jsonrpc": "2.0", "id": id, "error": { "code": -32601, "message": "method not found" } })),
        };
        Some(json!({ "jsonrpc": "2.0", "id": id, "result": result }))
    }
}

/// Compare all bytes, so that the time does not show how many were right.
fn same(a: &[u8], b: &[u8]) -> bool { a.len() == b.len() && a.iter().zip(b).fold(0, |d, (x, y)| d | (x ^ y)) == 0 }

fn main() {
    let env = |k: &str, d: &str| std::env::var(k).unwrap_or_else(|_| d.to_string());
    let api = env("GO1_API", "127.0.0.1:8000");
    go1_proto::lockout::local_or_robot(&[&api]);
    let key = env("GO1_BODY_KEY", "");
    if key.len() < 32 { eprintln!("go1-body: GO1_BODY_KEY needs at least 32 characters"); std::process::exit(78); }
    let body = Body { api, token: env("GO1_API_TOKEN", ""), may_move: env("GO1_BODY_MOVE", "1") != "0", order: AtomicU64::new(0) };
    let listen = env("GO1_BODY_LISTEN", "127.0.0.1:8020");
    // After power-on the address of the private network comes some seconds later than this program.
    let mut said = String::new();
    let server = loop {
        match tiny_http::Server::http(&listen) {
            Ok(s) => break s,
            Err(e) => { let e = e.to_string(); if e != said { eprintln!("go1-body: waits for {listen}: {e}"); said = e; } std::thread::sleep(std::time::Duration::from_secs(1)); }
        }
    };
    eprintln!("go1-body: MCP at http://{listen}/mcp, moving {}", if body.may_move { "allowed" } else { "off" });
    let wanted = format!("Bearer {key}");
    let work = || for mut req in server.incoming_requests() {
        let status = |r: tiny_http::Request, c: u16| { let _ = r.respond(tiny_http::Response::empty(c)); };
        if !req.headers().iter().any(|h| h.field.equiv("Authorization") && same(h.value.as_str().as_bytes(), wanted.as_bytes())) { status(req, 401); continue; }
        // A browser page must not reach the body.
        if req.headers().iter().any(|h| h.field.equiv("Origin")) { status(req, 403); continue; }
        if req.url() != "/mcp" { status(req, 404); continue; }
        if *req.method() != tiny_http::Method::Post { status(req, 405); continue; }
        let mut raw = Vec::new();
        let _ = req.as_reader().take(65536).read_to_end(&mut raw);
        let answer = match serde_json::from_slice::<Value>(&raw) {
            Ok(m) => body.rpc(&m),
            Err(_) => { status(req, 400); continue; }
        };
        match answer {
            None => status(req, 202),
            Some(v) => { let _ = req.respond(tiny_http::Response::from_string(v.to_string()).with_header(tiny_http::Header::from_bytes("Content-Type", "application/json").unwrap())); }
        }
    };
    // Several: `stop` must pass while another skill waits.
    std::thread::scope(|t| for _ in 0..6 { t.spawn(work); });
}

#[cfg(test)]
mod tests {
    use super::*;

    fn body(may_move: bool) -> Body { Body { api: "127.0.0.1:1".into(), token: String::new(), may_move, order: AtomicU64::new(0) } }

    #[test]
    fn target_turns_with_the_body() {
        let p = json!({ "x": 1., "y": 2., "yaw_deg": 90. });
        let t = target(&p, 3., 1.).unwrap();
        assert!((t[0] - 0.).abs() < 1e-5 && (t[1] - 5.).abs() < 1e-5, "{t:?}");
        assert!(target(&json!({}), 1., 0.).is_none());
    }

    #[test]
    fn turning_over_the_seam() {
        assert_eq!(turned(170., -170.), 20.);
        assert_eq!(turned(-170., 170.), -20.);
    }

    #[test]
    fn without_permission_there_are_no_moves() {
        let b = body(false);
        let r = b.rpc(&json!({ "id": 1, "method": "tools/list" })).unwrap().to_string();
        assert!(r.contains("\"stop\"") && !r.contains("stand_up"));
        let r = b.rpc(&json!({ "id": 2, "method": "tools/call", "params": { "name": "walk", "arguments": { "forward": 1 } } })).unwrap();
        assert_eq!(r["result"]["isError"], true);
        assert_eq!(b.order.load(Ordering::SeqCst), 0);
    }

    #[test]
    fn bad_numbers_and_messages() {
        for v in [json!({}), json!({ "d": "x" }), json!({ "d": 1e9 })] { assert!(number(&v, "d", 15.).is_err()); }
        let b = body(true);
        assert!(b.rpc(&json!({ "method": "notifications/initialized" })).is_none());
        assert_eq!(b.rpc(&json!({ "id": 1, "method": "x" })).unwrap()["error"]["code"], -32601);
        assert!(!same(b"abc", b"abd") && !same(b"ab", b"abc") && same(b"abc", b"abc"));
    }
}
