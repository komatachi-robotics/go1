//! Everything the agent can do, one entry each. To add a skill, add an entry: the server and the agent need no change.

use crate::{movement, number, target, text, Answer, Body, FAR, SIDEWAYS, SPEED, TURN_RATE, WAIT_S};
use base64::Engine;
use go1_proto::policy::{BALANCES, TRICKS};
use serde_json::{json, Value};

/// Not the ones on two legs: a person orders those, next to the robot.
fn safe_tricks() -> Vec<&'static str> { TRICKS.iter().map(|t| t.0).filter(|n| !BALANCES.iter().any(|b| b.0 == *n)).collect() }

#[derive(Clone, Copy, PartialEq)]
pub enum Kind {
    /// Changes nothing: runs beside an order.
    Sense,
    /// Replaces the order that runs now. Always there.
    Stop,
    /// Replaces the order that runs now. Not in the table without permission to move.
    Move,
}

pub struct Tool {
    pub name: &'static str,
    pub kind: Kind,
    about: &'static str,
    /// Inputs in the form of JSON Schema; `need` are the required ones.
    inputs: Value,
    need: &'static [&'static str],
    /// `mine`: the number of this order, see `Body::watch`.
    pub run: fn(&Body, &Value, u64) -> Answer,
}

impl Tool {
    pub fn describe(&self) -> Value {
        json!({ "name": self.name, "description": self.about, "inputSchema": { "type": "object", "properties": self.inputs, "required": self.need } })
    }
}

fn range(low: f32, high: f32, about: &str) -> Value { json!({ "type": "number", "minimum": low, "maximum": high, "description": about }) }

fn standing(s: &Value) -> Option<&'static str> { (s["phase"] == "standing").then_some("standing") }
fn lying(s: &Value) -> Option<&'static str> { matches!(s["phase"].as_str(), Some("lying" | "passive")).then_some("lying") }

fn look(b: &Body, args: &Value, _: u64) -> Answer {
    let camera = args["camera"].as_str().unwrap_or("face");
    if !camera.bytes().all(|c| c.is_ascii_lowercase()) { return Err("unknown camera".into()); }
    let jpg = b.http("GET", &format!("/camera/{camera}.jpg"), "")?;
    if !jpg.starts_with(&[0xff, 0xd8]) { return Err("this camera gave no picture".into()); }
    Ok(json!([{ "type": "image", "mimeType": "image/jpeg", "data": base64::engine::general_purpose::STANDARD.encode(jpg) }, { "type": "text", "text": format!("Camera {camera}, now.") }]))
}

fn walk_to(b: &Body, mine: u64, [x, y]: [f32; 2]) -> Answer {
    b.post("/goto", json!({ "x": x, "y": y, "speed": SPEED }))?;
    b.watch(mine, Body::mission)
}

pub fn all() -> Vec<Tool> {
    use Kind::*;
    let none = json!({});
    vec![
        Tool { name: "feel", kind: Sense, inputs: none.clone(), need: &[],
            about: "Your body now: posture, battery, faults, tilt, speed, each leg (bend of the knee, load of its motors, foot sensor), heat of the motors, position (metres, start of the walk is 0,0), what the current order does, distance to the next obstacle.",
            run: |b, _, _| b.feel().map(text) },
        Tool { name: "look", kind: Sense, inputs: json!({ "camera": { "type": "string", "enum": ["face", "chin", "left", "right", "belly"] } }), need: &[],
            about: "Look through one of your cameras. face looks ahead, chin at the ground in front, left and right to the sides, belly down. Fisheye: things look smaller and farther than they are.",
            run: look },
        Tool { name: "wait", kind: Sense, inputs: none.clone(), need: &[],
            about: "Watch the current order for up to 8 seconds and get the result.",
            run: |b, _, mine| b.watch(mine, Body::mission) },
        Tool { name: "lights", kind: Sense, inputs: json!({ "color": { "type": "string", "description": "rrggbb, off, or auto" } }), need: &["color"],
            about: "Colour of your face lights.",
            run: |b, args, _| { b.post("/light", json!({ "color": args["color"] }))?; Ok(text("done")) } },
        Tool { name: "stop", kind: Stop, inputs: none.clone(), need: &[],
            about: "Stop walking now and stand still. Always allowed.",
            run: |b, _, _| { b.post("/stop", json!({}))?; b.feel().map(text) } },
        Tool { name: "stand_up", kind: Move, inputs: none.clone(), need: &[],
            about: "Stand up from lying. Needed before walking.",
            run: |b, _, mine| { b.post("/stand", json!({}))?; b.watch(mine, standing) } },
        Tool { name: "lie_down", kind: Move, inputs: none.clone(), need: &[],
            about: "Lie down slowly.",
            run: |b, _, mine| { b.post("/lie_down", json!({}))?; b.watch(mine, lying) } },
        Tool { name: "get_up", kind: Move, inputs: none.clone(), need: &[],
            about: "After a fall: one try to get back on your feet.",
            run: |b, _, mine| { b.post("/get_up", json!({}))?; b.watch(mine, standing) } },
        Tool { name: "trick", kind: Move, inputs: json!({ "name": { "type": "string", "enum": safe_tricks() } }), need: &["name"],
            about: "Do a trick on the spot, all feet on the ground. You must stand.",
            run: |b, args, mine| {
                if !safe_tricks().iter().any(|n| args["name"] == *n) { return Err("unknown trick".into()); }
                b.post("/trick", json!({ "name": args["name"] }))?;
                b.watch(mine, |s| (s["goal"] == "stand" && s["phase"] == "standing").then_some("done"))
            } },
        Tool { name: "turn", kind: Move, inputs: json!({ "degrees": range(-180., 180., "positive is left") }), need: &["degrees"],
            about: "Turn on the spot.",
            run: |b, args, mine| b.turn(mine, number(args, "degrees", 180.)?) },
        Tool { name: "move", kind: Move, need: &["seconds"],
            about: "Move freely for up to 8 seconds: any direction, turning and body height together. Without speed it steps on the spot at that height. The body is upright again at the end. It stops before obstacles.",
            inputs: json!({ "seconds": range(0.2, WAIT_S, "how long"), "forward": range(-SPEED, SPEED, "m/s, negative is back"), "left": range(-SIDEWAYS, SIDEWAYS, "m/s sideways, negative is right"),
                "turn": range(-TURN_RATE, TURN_RATE, "rad/s, positive is left"), "height_cm": range(-12., 4., "body height against normal: -12 is a deep crouch, 4 is tall") }),
            run: |b, args, mine| b.go(mine, number(args, "seconds", WAIT_S)?, movement(args)?) },
        Tool { name: "walk", kind: Move, inputs: json!({ "forward": range(-FAR, FAR, "metres ahead, negative is behind"), "left": range(-FAR, FAR, "metres to the left, negative is right") }), need: &["forward"],
            about: "Walk to a point relative to where you stand and look now. You find a way around obstacles by yourself. Returns after at most 8 seconds; then use wait.",
            run: |b, args, mine| {
                let left = args.get("left").filter(|v| !v.is_null()).map_or(Ok(0.), |_| number(args, "left", FAR))?;
                walk_to(b, mine, target(&b.state()?["pose"], number(args, "forward", FAR)?, left).ok_or("I do not know where I am")?)
            } },
        Tool { name: "go_to", kind: Move, inputs: json!({ "x": { "type": "number" }, "y": { "type": "number" } }), need: &["x", "y"],
            about: "Walk to a position from feel (x, y in metres).",
            run: |b, args, mine| walk_to(b, mine, [number(args, "x", 1000.)?, number(args, "y", 1000.)?]) },
        Tool { name: "come_back", kind: Move, inputs: none, need: &[],
            about: "Walk back to the start on the way you came.",
            run: |b, _, mine| { b.post("/return", json!({ "speed": SPEED }))?; b.watch(mine, Body::mission) } },
    ]
}
