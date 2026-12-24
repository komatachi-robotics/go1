//! What the robot feels and sees now, for the voice model: the state of go1d in plain words and one picture of each camera.
//! With it the voice answers "what do you see" and "how are you" at once and from facts, without the slow agent.

use serde_json::Value;
use std::io::Read;
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// Cameras of go1d and what they look at.
const EYES: [(&str, &str); 5] = [("face", "front, looking ahead"), ("left", "left side"), ("right", "right side"),
    ("chin", "chin, looking down at the ground in front"), ("belly", "belly, looking down")];

#[derive(Clone)]
pub struct Feeling { pub body: String, pub pictures: Vec<(&'static str, Vec<u8>)> }

/// The state of go1d in the words of the robot.
fn words(s: &Value) -> String {
    if s["connected"] != true { return "I do not feel my legs: no connection to my motors.".into(); }
    let mut t = vec![];
    let on = |k: &str| s[k] == true;
    let up = on("standing");
    t.push(if up { "I am standing.".into() } else { "I am not standing; I rest on my belly, legs folded.".to_string() });
    if let Some(f) = s["fault"].as_str() { t.push(format!("Something is wrong with me: {f}.")); }
    let first: Vec<&str> = s["before_start"].as_array().into_iter().flatten().filter_map(Value::as_str).collect();
    if !on("motors_allowed") { t.push("I may not use my motors now, so I cannot stand up or walk until my owner allows it.".into()); }
    if !up && !first.is_empty() { t.push(format!("Before I can stand up, by hand: {}.", first.join("; "))); }
    if let Some(p) = s["battery"]["percent"].as_f64() { t.push(format!("Battery {p:.0} percent{}.", if p < 20. { ", I must be charged soon" } else { "" })); }
    let tilt = s["pose"]["roll_deg"].as_f64().unwrap_or(0.).hypot(s["pose"]["pitch_deg"].as_f64().unwrap_or(0.));
    if tilt > 12. { t.push(format!("I am tilted by {tilt:.0} degrees.")); }
    let speed = s["velocity"]["x"].as_f64().unwrap_or(0.).hypot(s["velocity"]["y"].as_f64().unwrap_or(0.));
    t.push(if speed > 0.05 { format!("I am moving, {speed:.1} metres per second.") } else { "I am not moving.".into() });
    let m = &s["mission"];
    if let Some(x) = m["state"].as_str().filter(|x| *x != "none") {
        t.push(format!("My walk to a point: {x}{}.", m["left_m"].as_f64().map_or(String::new(), |l| format!(", {l:.1} metres left"))));
        if m["blocked"] == true { t.push("The way is blocked.".into()); }
    }
    t.join(" ")
}

/// The newest feeling, renewed all the time, so that it is there at the wake word. It stays in memory on the robot.
pub fn watch(api: String, eyes: bool) -> Arc<Mutex<Option<Feeling>>> {
    let newest = Arc::new(Mutex::new(None));
    let to = newest.clone();
    std::thread::spawn(move || loop {
        let f = now(&api, eyes);
        *to.lock().unwrap() = Some(f);
        std::thread::sleep(Duration::from_secs(2));
    });
    newest
}

/// Ask go1d. Takes about a second: some cameras are slow.
fn now(api: &str, eyes: bool) -> Feeling {
    let web = ureq::AgentBuilder::new().timeout(Duration::from_millis(1500)).build();
    let get = |path: &str| -> Option<Vec<u8>> {
        let mut b = vec![];
        web.get(&format!("http://{api}{path}")).call().ok()?.into_reader().take(1 << 20).read_to_end(&mut b).ok()?;
        Some(b)
    };
    let mut body = get("/state").and_then(|b| serde_json::from_slice(&b).ok()).map_or("I do not feel my body: its program does not answer.".into(), |s| words(&s));
    let mut pictures = vec![];
    if eyes {
        let mut blind = vec![];
        for (name, what) in EYES {
            match get(&format!("/camera/{name}.jpg")).filter(|j| j.starts_with(&[0xff, 0xd8])) { Some(j) => pictures.push((what, j)), None => blind.push(name.replace("face", "front")) }
        }
        if pictures.is_empty() { body += " All my cameras are blind now: I see nothing."; }
        else if !blind.is_empty() { body += &format!(" Blind cameras now: {}. The others see.", blind.join(", ")); }
    }
    Feeling { body, pictures }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn body_in_words() {
        let lying = words(&json!({ "connected": true, "standing": false, "motors_allowed": false, "battery": { "percent": 40 }, "before_start": ["open the knee"], "pose": { "roll_deg": 1., "pitch_deg": -2. }, "velocity": { "x": 0., "y": 0. }, "mission": { "state": "none" } }));
        for w in ["not standing", "may not use my motors", "open the knee", "40 percent", "not moving"] { assert!(lying.contains(w), "{w}: {lying}"); }
        assert!(!lying.contains("walk to a point") && !lying.contains("tilted"));
        let walks = words(&json!({ "connected": true, "standing": true, "motors_allowed": true, "battery": { "percent": 12 }, "before_start": ["old"], "velocity": { "x": 0.5, "y": 0. }, "mission": { "state": "going", "left_m": 3.24, "blocked": true } }));
        for w in ["I am standing", "12 percent, I must", "0.5 metres per second", "3.2 metres left", "blocked"] { assert!(walks.contains(w), "{w}: {walks}"); }
        assert!(!walks.contains("old") && !walks.contains("may not"));
        assert!(words(&json!({ "connected": false })).contains("do not feel"));
        assert!(words(&json!({})).contains("do not feel"));
    }

    #[test]
    fn no_robot_is_no_crash() {
        let f = now("127.0.0.1:1", true);
        assert!(f.body.contains("do not feel my body") && f.body.contains("I see nothing") && f.pictures.is_empty());
    }
}
