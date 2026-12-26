//! Many deliveries in seconds: the real map, planner and route code, a robot that glides over the ground, and the view of
//! the front camera. No legs, no physics: it shows if the way finding is good, not if the robot can walk it.
//!
//!   python sim/world.py 200 | cargo run --release -p go1-nav --example explore
//!
//! Input: layouts of NX * NY heights, f32, one row per y (sim/world.py).
use go1_nav::plan::{Planner, View, Way};
use go1_nav::route::{Route, Step, Trail};
use go1_terrain::{ground::GroundMap, Pose};
use std::io::Read;

const NX: usize = 361;
const NY: usize = 201;
const CELL: f32 = 0.05;
const STATION: [f32; 2] = [12., 0.];
/// The legs measure distance too long.
const LONG: f32 = 1.03;

struct Ground<'a>(&'a [f32]);
impl Ground<'_> {
    fn at(&self, x: f32, y: f32) -> f32 {
        let (i, j) = (((x + 3.) / CELL).round(), ((y + 5.) / CELL).round());
        if i < 0. || j < 0. || i >= NX as f32 || j >= NY as f32 { return -0.7; }
        self.0[j as usize * NX + i as usize]
    }
    /// Why the robot cannot be here, if so.
    fn bad(&self, x: f32, y: f32, yaw: f32) -> Option<&'static str> {
        let (s, c) = yaw.sin_cos();
        let at = |a: f32, b: f32| self.at(x + c * a - s * b, y + s * a + c * b);
        let feet = [at(0.19, 0.13), at(0.19, -0.13), at(-0.19, 0.13), at(-0.19, -0.13)];
        let low = feet.iter().copied().fold(f32::MAX, f32::min);
        if low < -0.45 { return Some("in the trench"); }
        // The ground never rises above 0.1 m, blocks are 0.2 m and higher.
        for i in -5..=5 { for j in -3..=3 { if at(i as f32 * 0.06, j as f32 * 0.055) > 0.15 { return Some("at a block"); } } }
        let slope = (at(0.15, 0.) - at(-0.15, 0.)).hypot(at(0., 0.15) - at(0., -0.15)) / 0.3;
        (slope > 0.6).then_some("in a pit")
    }
}

struct Noise(u32);
impl Noise {
    /// About normal, width 1.
    fn next(&mut self) -> f32 {
        (0..4).map(|_| { self.0 = self.0.wrapping_mul(1664525).wrapping_add(1013904223); (self.0 >> 16) as f32 / 65536. - 0.5 }).sum::<f32>() * 1.73
    }
}

/// Points as sim/eyes.py makes them: 48 x 36 rays, 0.25 to 2 m, error 2 % of the distance squared.
fn look(g: &Ground, pose: &Pose, noise: &mut Noise) -> Vec<[f32; 3]> {
    let (sd, cd) = 25f32.to_radians().sin_cos();
    let mut out = vec![];
    for i in 0..48 { for j in 0..36 {
        let (u, v) = ((-45. + i as f32 * 90. / 47f32).to_radians().tan(), (-30. + j as f32 * 60. / 35f32).to_radians().tan());
        let k = (1. + u * u + v * v).sqrt();
        let (a, b, c) = (1. / k, -u / k, -v / k);
        let ray = [cd * a + sd * c, b, cd * c - sd * a];
        let at = |d: f32| [0.27 + ray[0] * d, ray[1] * d, 0.05 + ray[2] * d];
        let mut d = 0.1;
        while d < 2. {
            let w = pose.apply(&at(d));
            let high = w[2] - g.at(w[0], w[1]);
            if high < 0. { if d > 0.25 { out.push(at(d + noise.next() * 0.02 * d * d)); } break; }
            d += if w[2] > 0.55 { 0.1 } else { 0.03 };
        }
    } }
    out
}

fn deliver(g: &Ground, seed: u32) -> (String, f32) {
    // Can it be done at all, for one who knows the ground?
    let all = View { side: 700, cell: CELL, ground: &|x, y| Some((g.at(x, y), 0.)) };
    let mut p = Planner::new(0.08);
    p.survey(&all, [0.; 2], 0.);
    if p.plan(&all, [0.; 2], STATION, 0.3) == Way::None { return ("impossible".into(), 0.); }

    let mut noise = Noise(seed);
    let (mut map, mut planner, mut trail) = (GroundMap::new(240, CELL), Planner::new(0.08), Trail::default());
    let (mut at, mut est, mut yaw, mut v, mut w, mut length) = ([0f32; 2], [0f32; 2], 0f32, [0f32; 2], 0f32, 0f32);
    for back in [false, true] {
        let points = if back { trail.back() } else { vec![STATION] };
        let mut route = Route::new(points, back, 0.5, 0.8).unwrap();
        let (mut via, mut none, mut t) = (None, 0., 0f32);
        let name = |what: &str| format!("{what}{}", if back { ", way back" } else { "" });
        loop {
            if (t * 50.).round() as u32 % 5 == 0 {
                let z = |x: f32, y: f32| g.at(x, y);
                let (s, c) = yaw.sin_cos();
                let pitch = -((z(at[0] + 0.19 * c, at[1] + 0.19 * s) - z(at[0] - 0.19 * c, at[1] - 0.19 * s)) / 0.38).atan();
                let pose = |p: [f32; 2]| Pose::from_xyz_rpy([p[0], p[1], z(at[0], at[1]) + 0.3], 0., pitch, yaw);
                let points = look(g, &pose(at), &mut noise);
                map.recenter(est[0], est[1]);
                map.insert(&points, &pose(est));
                let view = View { side: 240, cell: CELL, ground: &|x, y| map.at(x, y) };
                planner.survey(&view, est, yaw);
                let (goal, near) = route.target(est);
                via = match planner.plan(&view, est, goal, near) { Way::To(p) => Some(p), Way::None => None };
            }
            let mut to = [0f32; 3];
            if via.is_some() {
                none = 0.;
                match route.step(est, yaw, via, 0.02) {
                    Step::Go(v) => to = v,
                    Step::Arrived => break,
                    Step::Stuck => return (name("stuck"), length),
                }
            } else {
                none += 0.02;
                if none > 5. { return (name("no way"), length); }
            }
            for i in 0..2 { v[i] += (to[i] - v[i]) * 0.06; }
            w += (to[2] - w) * 0.1;
            yaw += w * 0.02;
            let (dx, dy) = ((v[0] * yaw.cos() - v[1] * yaw.sin()) * 0.02, (v[0] * yaw.sin() + v[1] * yaw.cos()) * 0.02);
            at = [at[0] + dx, at[1] + dy];
            est = [est[0] + LONG * dx, est[1] + LONG * dy];
            length += v[0].hypot(v[1]) * 0.02;
            trail.add(est, yaw);
            t += 0.02;
            if let Some(why) = g.bad(at[0], at[1], yaw) { return (name(why), length); }
            if t > 240. { return (name("too long"), length); }
        }
    }
    ("delivered".into(), length)
}

fn main() {
    let mut b = vec![];
    std::io::stdin().read_to_end(&mut b).expect("read");
    let h: Vec<f32> = b.chunks_exact(4).map(|c| f32::from_le_bytes(c.try_into().unwrap())).collect();
    let layouts: Vec<&[f32]> = h.chunks_exact(NX * NY).collect();
    let next = std::sync::atomic::AtomicUsize::new(0);
    let done = std::sync::Mutex::new(vec![]);
    std::thread::scope(|s| for _ in 0..4 { s.spawn(|| loop {
        let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let Some(l) = layouts.get(i) else { break };
        let r = deliver(&Ground(l), i as u32 + 1);
        done.lock().unwrap().push((i + 1, r.0, r.1));
    }); });
    let mut done = done.into_inner().unwrap();
    done.sort_by_key(|d| d.0);
    let mut kinds: std::collections::BTreeMap<&str, Vec<usize>> = Default::default();
    for (i, what, _) in &done { kinds.entry(what).or_default().push(*i); }
    for (what, which) in &kinds { println!("{:4}  {what}: layouts {:?}", which.len(), &which[..which.len().min(12)]); }
    let good: Vec<f32> = done.iter().filter(|d| d.1 == "delivered").map(|d| d.2).collect();
    let possible = done.iter().filter(|d| d.1 != "impossible").count();
    println!("delivered {} of {possible} possible, {:.1} m on average there and back", good.len(), good.iter().sum::<f32>() / good.len().max(1) as f32);
}
