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

/// One thing it can feel, in its own words. None: nothing to say.
type Sense = fn(&Value) -> Option<String>;

/// All senses, in the order of speaking. To feel more, add an entry.
const SENSES: [Sense; 11] = [posture, fault, lock, by_hand, battery, knees, effort, heat, tilt, speed, mission];

fn num(v: &Value) -> f64 { v.as_f64().unwrap_or(0.) }
fn list(v: &Value) -> Vec<&Value> { v.as_array().into_iter().flatten().collect() }
fn name(leg: &Value) -> &str { leg["name"].as_str().unwrap_or("?") }

fn posture(s: &Value) -> Option<String> {
    // Legs that are not folded: on a stand, held by somebody, or just open on the floor. It cannot tell which.
    Some(match (s["standing"] == true, list(&s["before_start"]).is_empty()) {
        (true, _) => "I am standing.",
        (_, true) => "I am not standing; I rest on my belly, legs folded.",
        _ => "I am not standing, and my legs are not folded: I hang on a stand, somebody holds me, or I lie with open legs.",
    }.into())
}
fn fault(s: &Value) -> Option<String> { s["fault"].as_str().map(|f| format!("Something is wrong with me: {f}.")) }
fn lock(s: &Value) -> Option<String> { (s["motors_allowed"] != true).then(|| "I may not use my motors now, so I cannot stand up or walk until my owner allows it.".into()) }
fn by_hand(s: &Value) -> Option<String> {
    let first: Vec<&str> = list(&s["before_start"]).into_iter().filter_map(Value::as_str).collect();
    (s["standing"] != true && !first.is_empty()).then(|| format!("Before I can stand up, by hand: {}.", first.join("; ")))
}
fn battery(s: &Value) -> Option<String> { s["battery"]["percent"].as_f64().map(|p| format!("Battery {p:.0} percent{}.", if p < 20. { ", I must be charged soon" } else { "" })) }
fn knees(s: &Value) -> Option<String> {
    let k: Vec<String> = list(&s["legs"]).into_iter().map(|l| format!("{} {:.0}", name(l), num(&l["knee_deg"]))).collect();
    (!k.is_empty()).then(|| format!("My knees are bent by {} degrees.", k.join(", ")))
}
fn effort(s: &Value) -> Option<String> {
    let hard = list(&s["legs"]).into_iter().max_by(|a, b| num(&a["load_nm"]).total_cmp(&num(&b["load_nm"])))?;
    (num(&hard["load_nm"]) > 12.).then(|| format!("My {} leg works hard.", name(hard)))
}
fn heat(s: &Value) -> Option<String> {
    s["hottest_motor_c"].as_f64().filter(|c| *c > 0.).map(|c| format!("My hottest motor has {c:.0} degrees Celsius{}.", if c >= 65. { ", too hot, I need a rest" } else { "" }))
}
fn tilt(s: &Value) -> Option<String> {
    let t = num(&s["pose"]["roll_deg"]).hypot(num(&s["pose"]["pitch_deg"]));
    (t > 12.).then(|| format!("I am tilted by {t:.0} degrees."))
}
fn speed(s: &Value) -> Option<String> {
    let v = num(&s["velocity"]["x"]).hypot(num(&s["velocity"]["y"]));
    Some(if v > 0.05 { format!("I am moving, {v:.1} metres per second.") } else { "I am not moving.".into() })
}
fn mission(s: &Value) -> Option<String> {
    let m = &s["mission"];
    let state = m["state"].as_str().filter(|x| *x != "none")?;
    let left = m["left_m"].as_f64().map_or(String::new(), |l| format!(", {l:.1} metres left"));
    Some(format!("My walk to a point: {state}{left}.{}", if m["blocked"] == true { " The way is blocked." } else { "" }))
}

/// The state of go1d in the words of the robot.
fn words(s: &Value) -> String {
    if s["connected"] != true { return "I do not feel my legs: no connection to my motors.".into(); }
    SENSES.iter().filter_map(|sense| sense(s)).collect::<Vec<_>>().join(" ")
}

/// What somebody did to the resting body between two looks. With its own motors at work it cannot tell, and says nothing.
fn touched(old: &Value, new: &Value) -> Option<String> {
    if [old, new].iter().any(|s| s["phase"] != "passive" || s["connected"] != true) { return None; }
    let n = |s: &Value, i: usize| s["joints"][i].as_f64();
    let mut t: Vec<String> = ["front right", "front left", "rear right", "rear left"].iter().enumerate()
        .filter(|(leg, _)| (0..3).any(|k| matches!((n(old, leg * 3 + k), n(new, leg * 3 + k)), (Some(a), Some(b)) if (a - b).abs() > 0.08)))
        .map(|(_, name)| format!("Somebody just moved my {name} leg.")).collect();
    let turn = |k: &str| (old["pose"][k].as_f64().unwrap_or(0.) - new["pose"][k].as_f64().unwrap_or(0.)).abs();
    if turn("roll_deg").max(turn("pitch_deg")) > 4. { t.push("Somebody just tilted or lifted me.".into()); }
    (!t.is_empty()).then(|| t.join(" "))
}

/// The newest feeling, renewed all the time, so that it is there at the wake word. It stays in memory on the robot.
pub fn watch(api: String, eyes: bool) -> Arc<Mutex<Option<Feeling>>> {
    let newest = Arc::new(Mutex::new(None));
    let to = newest.clone();
    let (mut last, mut touch) = (Value::Null, None::<(std::time::Instant, String)>);
    std::thread::spawn(move || loop {
        let (mut f, state) = now(&api, eyes);
        if let Some(t) = touched(&last, &state) { touch = Some((std::time::Instant::now(), t)); }
        last = state;
        // A touch stays in mind for 20 s.
        if let Some((_, t)) = touch.as_ref().filter(|(at, _)| at.elapsed() < Duration::from_secs(20)) { f.body += &format!(" {t}"); }
        *to.lock().unwrap() = Some(f);
        std::thread::sleep(Duration::from_secs(2));
    });
    newest
}

/// Ask go1d. Takes about a second: some cameras are slow.
fn now(api: &str, eyes: bool) -> (Feeling, Value) {
    let web = ureq::AgentBuilder::new().timeout(Duration::from_millis(1500)).build();
    let get = |path: &str| -> Option<Vec<u8>> {
        let mut b = vec![];
        web.get(&format!("http://{api}{path}")).call().ok()?.into_reader().take(1 << 20).read_to_end(&mut b).ok()?;
        Some(b)
    };
    let state = get("/state").and_then(|b| serde_json::from_slice(&b).ok()).unwrap_or(Value::Null);
    let mut body = if state.is_null() { "I do not feel my body: its program does not answer.".into() } else { words(&state) };
    let mut pictures = vec![];
    if eyes {
        let mut blind = vec![];
        for (name, what) in EYES {
            match get(&format!("/camera/{name}.jpg")).filter(|j| j.starts_with(&[0xff, 0xd8])) { Some(j) => pictures.push((what, j)), None => blind.push(name.replace("face", "front")) }
        }
        if pictures.is_empty() { body += " All my cameras are blind now: I see nothing."; }
        else if !blind.is_empty() { body += &format!(" Blind cameras now: {}. The others see.", blind.join(", ")); }
    }
    (Feeling { body, pictures }, state)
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
    fn feels_legs_heat_and_touch() {
        let s = |knee: f64, roll: f64, phase: &str| json!({ "connected": true, "phase": phase, "joints": [-0.3, 1.2, knee, 0.3, 1.2, -2.8, -0.3, 1.2, -2.8, 0.3, 1.2, -2.8], "pose": { "roll_deg": roll, "pitch_deg": 0. },
            "before_start": [], "hottest_motor_c": 71, "legs": [{ "name": "front right", "knee_deg": 158, "load_nm": 15., "foot": 3 }] });
        let (still, moved) = (s(-2.8, 0., "passive"), s(-2.5, 6., "passive"));
        let w = words(&still);
        for x in ["legs folded", "front right 158", "front right leg works hard", "71 degrees Celsius, too hot"] { assert!(w.contains(x), "{x}: {w}"); }
        assert_eq!(touched(&still, &still), None);
        let t = touched(&still, &moved).unwrap();
        assert!(t.contains("front right leg") && !t.contains("front left") && t.contains("tilted or lifted"), "{t}");
        assert_eq!(touched(&s(-2.8, 0., "walking"), &s(-2.0, 9., "walking")), None, "its own steps are no touch");
        assert_eq!(touched(&Value::Null, &moved), None);
    }

    #[test]
    fn no_robot_is_no_crash() {
        let (f, _) = now("127.0.0.1:1", true);
        assert!(f.body.contains("do not feel my body") && f.body.contains("I see nothing") && f.pictures.is_empty());
    }
}
