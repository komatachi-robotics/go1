//! The marker at the station: pictures of the front camera from go1-cam, only while a mission with a marker runs.

use crate::{http_get, Goal, Shared};
use go1_marker::{find, locate, Lens, Picture, SIZE};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// The station: this far before the marker, with the nose to it, m. From the marker to the middle of the robot.
const BEFORE: f32 = 1.0;
/// Farther away the heading of the marker is not measured well enough, m.
const FAR: f32 = 3.0;
/// Faster turning makes the time of the picture matter too much, rad/s.
const TURNING: f32 = 0.5;

/// `delay`: age of a picture when go1-cam has answered.
pub fn marker_loop(shared: Arc<Mutex<Shared>>, url: String, lens: Lens, delay: Duration) {
    let id = || { let s = shared.lock().unwrap(); s.dock.as_ref().filter(|_| s.goal == Goal::Mission).map(|d| d.id) };
    loop {
        std::thread::sleep(Duration::from_millis(50));
        let Some(id) = id() else { continue };
        let Ok(jpeg) = http_get(&url) else { std::thread::sleep(Duration::from_millis(500)); continue };
        let when = Instant::now() - delay;
        let Some(picture) = Picture::from_jpeg(&jpeg) else { continue };
        let Some(found) = find(&picture).into_iter().find(|f| f.id == id) else { continue };
        let [Some(a), Some(b), Some(c), Some(d)] = found.corners.map(|p| lens.ray(p)) else { continue };
        let mut s = shared.lock().unwrap();
        const BIT: Duration = Duration::from_millis(60);
        let (Some((at, rpy)), Some(before), Some(after)) = (s.sight.pose(when), s.sight.pose(when - BIT), s.sight.pose(when + BIT)) else { continue };
        if go1_nav::wrap(after.1[2] - before.1[2]).abs() > TURNING * 2. * BIT.as_secs_f32() { continue; }
        let Some(m) = locate(&[a, b, c, d], lens.at, rpy[0], rpy[1], SIZE).filter(|m| m.at[0].hypot(m.at[1]) < FAR) else { continue };
        let (sin, cos) = rpy[2].sin_cos();
        let heading = go1_nav::wrap(rpy[2] + m.heading);
        let place = [at[0] + cos * m.at[0] - sin * m.at[1] - BEFORE * heading.cos(), at[1] + sin * m.at[0] + cos * m.at[1] - BEFORE * heading.sin(), heading];
        if let Some(d) = s.dock.as_mut() { d.add(place); }
    }
}
