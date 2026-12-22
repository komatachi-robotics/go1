//! Route following and the way back. Runs on the robot, so a lost radio link does not stop a mission.

use crate::wrap;

pub type Point = [f32; 2];

/// Distance between remembered points, m.
const CRUMB: f32 = 0.25;
/// Longest remembered way: 5 km.
const CRUMBS: usize = 20_000;
/// A point on the way counts as reached at this distance, the last one at ARRIVE.
const PASS: f32 = 0.3;
pub const ARRIVE: f32 = 0.12;
/// Stuck: less than STUCK_M closer in STUCK_S seconds.
const STUCK_M: f32 = 0.15;
const STUCK_S: f32 = 6.0;

fn dist(a: Point, b: Point) -> f32 { (a[0] - b[0]).hypot(a[1] - b[1]) }

/// The way the robot walked. A loop is cut out, so the way back is never longer than needed.
#[derive(Default)]
pub struct Trail { points: Vec<Point> }

impl Trail {
    pub fn add(&mut self, p: Point) {
        let Some(last) = self.points.last() else { self.points.push(p); return };
        if dist(*last, p) < CRUMB || self.points.len() >= CRUMBS { return; }
        // Back at a place from before: forget the detour.
        if let Some(i) = self.points.iter().position(|q| dist(*q, p) < CRUMB * 0.9) {
            self.points.truncate(i + 1);
        } else {
            self.points.push(p);
        }
    }
    /// Points from here to the start.
    pub fn back(&self) -> Vec<Point> { self.points.iter().rev().copied().collect() }
    pub fn length(&self) -> f32 { self.points.windows(2).map(|w| dist(w[0], w[1])).sum() }
    pub fn clear(&mut self) { self.points.clear(); }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Step {
    /// Forward speed, m/s, and turn, rad/s.
    Go(f32, f32),
    Arrived,
    Stuck,
}

pub struct Route { points: Vec<Point>, next: usize, speed: f32, max_yaw: f32, best: f32, slow: f32 }

impl Route {
    /// `points` in order. Empty routes and values that are not finite are refused.
    pub fn new(points: Vec<Point>, speed: f32, max_yaw: f32) -> Option<Route> {
        let ok = !points.is_empty() && points.iter().flatten().all(|v| v.is_finite()) && speed > 0. && max_yaw > 0.;
        ok.then(|| Route { points, next: 0, speed, max_yaw, best: f32::MAX, slow: 0. })
    }

    /// Metres still to walk from `p`.
    pub fn left(&self, p: Point) -> f32 {
        let rest = &self.points[self.next.min(self.points.len() - 1)..];
        dist(p, rest[0]) + rest.windows(2).map(|w| dist(w[0], w[1])).sum::<f32>()
    }

    pub fn step(&mut self, p: Point, yaw: f32, dt: f32) -> Step {
        let last = self.points.len() - 1;
        while self.next < last && dist(p, self.points[self.next]) < PASS { self.next += 1; }
        let to = self.points[self.next];
        let away = dist(p, to);
        if self.next == last && away < ARRIVE { return Step::Arrived; }
        let left = self.left(p);
        let turn = wrap((to[1] - p[1]).atan2(to[0] - p[0]) - yaw);
        // Half a turn on the spot takes under 4 s.
        if left < self.best - STUCK_M { (self.best, self.slow) = (self.best.min(left), 0.); } else { self.slow += dt; }
        if self.slow > STUCK_S { return Step::Stuck; }
        let ahead = turn.cos().max(0.).powi(3);
        // Slow down for the last point; below 0.15 m/s the gait does not advance well.
        let speed = if self.next == last { self.speed.min((0.8 * away).max(0.15)) } else { self.speed };
        Step::Go(if turn.abs() > 0.8 { 0. } else { speed * ahead }, (1.5 * turn).clamp(-self.max_yaw, self.max_yaw))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A robot that does what it is told, a little late.
    fn walk(r: &mut Route, p: &mut Point, yaw: &mut f32, trail: &mut Trail, wall: Option<f32>) -> (Step, f32) {
        let (dt, mut v, mut w, mut t) = (0.02, 0f32, 0f32, 0f32);
        loop {
            match r.step(*p, *yaw, dt) {
                Step::Go(a, b) => { v += (a - v) * 0.1; w += (b - w) * 0.1; }
                end => return (end, t),
            }
            *yaw += w * dt;
            let x = p[0] + v * yaw.cos() * dt;
            if wall.is_none_or(|m| x < m) { p[0] = x; }
            p[1] += v * yaw.sin() * dt;
            trail.add(*p);
            t += dt;
            assert!(t < 300., "never ends at {p:?}");
        }
    }

    #[test]
    fn goes_there_and_returns_the_same_way() {
        let (mut p, mut yaw, mut trail) = ([0., 0.], 0., Trail::default());
        trail.add(p);
        let mut r = Route::new(vec![[4., 0.], [4., 3.]], 0.6, 1.).unwrap();
        assert_eq!(walk(&mut r, &mut p, &mut yaw, &mut trail, None).0, Step::Arrived);
        assert!(dist(p, [4., 3.]) < ARRIVE);
        assert!((5.5..8.5).contains(&trail.length()), "{}", trail.length());
        let back = trail.back();
        assert!(back.iter().any(|q| dist(*q, [3.9, 0.2]) < 0.5), "must use the corner, not the diagonal");
        let mut r = Route::new(back, 0.6, 1.).unwrap();
        assert_eq!(walk(&mut r, &mut p, &mut yaw, &mut trail, None).0, Step::Arrived);
        assert!(dist(p, [0., 0.]) < ARRIVE);
        assert!(trail.length() < 1., "the way back is used up: {}", trail.length());
    }

    #[test]
    fn target_behind_is_reached() {
        let (mut p, mut yaw) = ([0., 0.], 0.);
        let mut r = Route::new(vec![[-2., 0.]], 0.6, 1.).unwrap();
        assert_eq!(walk(&mut r, &mut p, &mut yaw, &mut Trail::default(), None).0, Step::Arrived);
    }

    #[test]
    fn a_wall_is_noticed() {
        let (mut p, mut yaw) = ([0., 0.], 0.);
        let mut r = Route::new(vec![[4., 0.]], 0.6, 1.).unwrap();
        let (end, t) = walk(&mut r, &mut p, &mut yaw, &mut Trail::default(), Some(1.));
        assert_eq!(end, Step::Stuck);
        assert!(t < 12., "{t}");
    }

    #[test]
    fn a_loop_is_cut_out() {
        let mut t = Trail::default();
        for i in 0..=20 { t.add([i as f32 * 0.3, 0.]); }
        let straight = t.length();
        for i in 1..=60 { let a = i as f32 / 60. * std::f32::consts::TAU; t.add([6. + a.sin(), 1. - a.cos()]); }
        assert!(t.length() < straight + 0.6, "{} {straight}", t.length());
    }

    #[test]
    fn bad_routes_are_refused() {
        assert!(Route::new(vec![], 0.5, 1.).is_none());
        assert!(Route::new(vec![[f32::NAN, 0.]], 0.5, 1.).is_none());
    }
}
