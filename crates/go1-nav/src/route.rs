//! Route following and the way back. Runs on the robot, so a lost radio link does not stop a mission.

use crate::wrap;

pub type Point = [f32; 2];

/// Distance between remembered points, m.
const CRUMB: f32 = 0.25;
/// Longest remembered way: 5 km.
const CRUMBS: usize = 20_000;
/// A point on the way counts as reached at this distance, the last one at ARRIVE.
const PASS: f32 = 0.3;
/// This near the last point the robot steps to it in any direction, m. Turning to a point so near makes it swing.
const NEAR: f32 = 0.35;
pub const ARRIVE: f32 = 0.12;
/// Turned to the wanted heading, rad.
const FACING: f32 = 0.1;
/// Stuck: less than STUCK_M away from the same place for STUCK_S seconds.
const STUCK_M: f32 = 0.15;
const STUCK_S: f32 = 6.0;

fn dist(a: Point, b: Point) -> f32 { (a[0] - b[0]).hypot(a[1] - b[1]) }

/// The way the robot walked. A loop is cut out, so the way back is never longer than needed.
#[derive(Default)]
pub struct Trail { points: Vec<Point>, yaw: f32 }

impl Trail {
    pub fn add(&mut self, p: Point, yaw: f32) {
        let Some(last) = self.points.last() else { self.points.push(p); self.yaw = yaw; return };
        if dist(*last, p) < CRUMB || self.points.len() >= CRUMBS { return; }
        // Back at a place from before: forget the detour.
        if let Some(i) = self.points.iter().position(|q| dist(*q, p) < CRUMB * 0.9) {
            self.points.truncate(i + 1);
        } else {
            self.points.push(p);
        }
    }
    /// Heading at the start.
    pub fn yaw(&self) -> f32 { self.yaw }
    /// Points from here to the start.
    pub fn back(&self) -> Vec<Point> { self.points.iter().rev().copied().collect() }
    pub fn length(&self) -> f32 { self.points.windows(2).map(|w| dist(w[0], w[1])).sum() }
    pub fn clear(&mut self) { self.points.clear(); }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Step {
    /// Speed forward and left, m/s, and turn, rad/s.
    Go([f32; 3]),
    Arrived,
    Stuck,
}

/// `trail`: the points only show the way, so an obstacle on one of them does not matter.
pub struct Route { points: Vec<Point>, trail: bool, next: usize, speed: f32, max_yaw: f32, anchor: Point, slow: f32, turn: f32, face: Option<f32>, there: bool }

impl Route {
    /// `points` in order. Empty routes and values that are not finite are refused.
    pub fn new(points: Vec<Point>, trail: bool, speed: f32, max_yaw: f32) -> Option<Route> {
        let ok = !points.is_empty() && points.iter().flatten().all(|v| v.is_finite()) && speed > 0. && max_yaw > 0.;
        ok.then(|| Route { points, trail, next: 0, speed, max_yaw, anchor: [f32::MAX; 2], slow: 0., turn: 0., face: None, there: false })
    }

    /// Heading to turn to at the last point.
    pub fn face(&mut self, yaw: f32) { self.face = Some(yaw); }

    /// Metres still to walk from `p`.
    pub fn left(&self, p: Point) -> f32 {
        let rest = &self.points[self.next.min(self.points.len() - 1)..];
        dist(p, rest[0]) + rest.windows(2).map(|w| dist(w[0], w[1])).sum::<f32>()
    }

    /// The last point was measured: go there instead.
    pub fn end_at(&mut self, p: Point) { if let Some(last) = self.points.last_mut() { *last = p; } }
    pub fn on_last(&self) -> bool { self.next + 1 == self.points.len() }

    /// Where a path planner should go now, and how near is enough. On a trail 1.5 m ahead.
    pub fn target(&self, p: Point) -> (Point, f32) {
        let last = self.points.len() - 1;
        if !self.trail { return (self.points[self.next], 0.1); }
        let i = (self.next..last).find(|i| dist(self.points[*i], p) > 1.5).unwrap_or(last);
        (self.points[i], if i == last { 0.1 } else { 0.5 })
    }

    /// `via`: a point on the planned way around obstacles. None: straight to the next point.
    pub fn step(&mut self, p: Point, yaw: f32, via: Option<Point>, dt: f32) -> Step {
        if let (true, Some(face)) = (self.there, self.face) { return self.turn_to(p, yaw, face, dt); }
        let last = self.points.len() - 1;
        if self.trail {
            // The nearest of the next points counts, so a detour does not lead back to a missed one.
            let end = (self.next + 12).min(last);
            let near = (self.next..=end).min_by(|a, b| dist(p, self.points[*a]).total_cmp(&dist(p, self.points[*b]))).unwrap();
            self.next = (near + 1).min(last);
        }
        while self.next < last && dist(p, self.points[self.next]) < PASS { self.next += 1; }
        let away = dist(p, self.points[self.next]);
        let to = via.unwrap_or(self.points[self.next]);
        if self.next == last && away < ARRIVE {
            let Some(face) = self.face else { return Step::Arrived };
            (self.there, self.slow, self.turn) = (true, 0., 0.);
            return self.turn_to(p, yaw, face, dt);
        }
        if self.next == last && away < NEAR && dist(to, self.points[last]) < 0.1 {
            self.slow += dt;
            if self.slow > 2. * STUCK_S { return Step::Stuck; }
            let (s, c) = (wrap((to[1] - p[1]).atan2(to[0] - p[0]) - yaw)).sin_cos();
            let speed = self.speed.min((0.8 * away).max(0.2));
            return Step::Go([speed * c, speed * s, 0.]);
        }
        let mut turn = wrap((to[1] - p[1]).atan2(to[0] - p[0]) - yaw);
        // A point behind: finish the turn in the direction it began.
        if turn.abs() > 2.0 && turn * self.turn < 0. { turn += self.turn.signum() * std::f32::consts::TAU; }
        self.turn = turn;
        // Half a turn on the spot takes under 4 s. A detour may lead away from the point: only movement counts.
        if dist(p, self.anchor) > STUCK_M { (self.anchor, self.slow) = (p, 0.); } else { self.slow += dt; }
        if self.slow > STUCK_S { return Step::Stuck; }
        let ahead = turn.cos().max(0.).powi(3);
        // Slow down for the last point; below 0.15 m/s the gait does not advance well.
        let speed = if self.next == last { self.speed.min((0.8 * away).max(0.15)) } else { self.speed };
        Step::Go([if turn.abs() > 0.8 { 0. } else { speed * ahead }, 0., (1.5 * turn).clamp(-self.max_yaw, self.max_yaw)])
    }

    /// On the spot: turning slides the robot 0.1 m away, so it also steps back to the point.
    /// Below 0.3 rad/s the gait does not turn well.
    fn turn_to(&mut self, p: Point, yaw: f32, face: f32, dt: f32) -> Step {
        let mut turn = wrap(face - yaw);
        if turn.abs() < FACING { return Step::Arrived; }
        if turn.abs() > 2.0 && turn * self.turn < 0. { turn += self.turn.signum() * std::f32::consts::TAU; }
        self.turn = turn;
        self.slow += dt;
        if self.slow > 2. * STUCK_S { return Step::Stuck; }
        let (to, (s, c)) = (self.points[self.points.len() - 1], yaw.sin_cos());
        let (x, y) = (to[0] - p[0], to[1] - p[1]);
        let back = 1.5 * (0.2 / (1.5 * x.hypot(y)).max(0.2));
        Step::Go([back * (c * x + s * y), back * (c * y - s * x), turn.signum() * (1.5 * turn.abs()).max(0.3).min(self.max_yaw)])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A robot that does what it is told, a little late.
    fn walk(r: &mut Route, p: &mut Point, yaw: &mut f32, trail: &mut Trail, wall: Option<f32>) -> (Step, f32) {
        let (dt, mut v, mut t) = (0.02, [0f32; 3], 0f32);
        loop {
            match r.step(*p, *yaw, None, dt) {
                Step::Go(to) => for i in 0..3 { v[i] += (to[i] - v[i]) * 0.1; },
                end => return (end, t),
            }
            *yaw += v[2] * dt;
            let (s, c) = yaw.sin_cos();
            let x = p[0] + (v[0] * c - v[1] * s) * dt;
            if wall.is_none_or(|m| x < m) { p[0] = x; }
            p[1] += (v[0] * s + v[1] * c) * dt;
            trail.add(*p, *yaw);
            t += dt;
            assert!(t < 300., "never ends at {p:?}");
        }
    }

    #[test]
    fn goes_there_and_returns_the_same_way() {
        let (mut p, mut yaw, mut trail) = ([0., 0.], 0., Trail::default());
        trail.add(p, yaw);
        let mut r = Route::new(vec![[4., 0.], [4., 3.]], false, 0.6, 1.).unwrap();
        assert_eq!(walk(&mut r, &mut p, &mut yaw, &mut trail, None).0, Step::Arrived);
        assert!(dist(p, [4., 3.]) < ARRIVE);
        assert!((5.5..8.5).contains(&trail.length()), "{}", trail.length());
        let back = trail.back();
        assert!(back.iter().any(|q| dist(*q, [3.9, 0.2]) < 0.5), "must use the corner, not the diagonal");
        let mut r = Route::new(back, true, 0.6, 1.).unwrap();
        r.face(trail.yaw());
        assert_eq!(walk(&mut r, &mut p, &mut yaw, &mut trail, None).0, Step::Arrived);
        assert!(dist(p, [0., 0.]) < ARRIVE + 0.03);
        assert!(wrap(yaw).abs() < FACING, "must look the same way as at the start: {yaw}");
        assert!(trail.length() < 1., "the way back is used up: {}", trail.length());
    }

    #[test]
    fn target_behind_is_reached() {
        let (mut p, mut yaw) = ([0., 0.], 0.);
        let mut r = Route::new(vec![[-2., 0.]], false, 0.6, 1.).unwrap();
        assert_eq!(walk(&mut r, &mut p, &mut yaw, &mut Trail::default(), None).0, Step::Arrived);
    }

    #[test]
    fn target_that_moves_behind_does_not_change_the_turn() {
        let mut r = Route::new(vec![[-2., 0.]], false, 0.6, 1.).unwrap();
        for side in [0.1, -0.1, 0.1, -0.1] {
            assert!(matches!(r.step([0., 0.], 0., Some([-1., side]), 0.02), Step::Go([v, _, w]) if v == 0. && w > 0.));
        }
    }

    #[test]
    fn a_wall_is_noticed() {
        let (mut p, mut yaw) = ([0., 0.], 0.);
        let mut r = Route::new(vec![[4., 0.]], false, 0.6, 1.).unwrap();
        let (end, t) = walk(&mut r, &mut p, &mut yaw, &mut Trail::default(), Some(1.));
        assert_eq!(end, Step::Stuck);
        assert!(t < 12., "{t}");
    }

    #[test]
    fn a_loop_is_cut_out() {
        let mut t = Trail::default();
        for i in 0..=20 { t.add([i as f32 * 0.3, 0.], 0.); }
        let straight = t.length();
        for i in 1..=60 { let a = i as f32 / 60. * std::f32::consts::TAU; t.add([6. + a.sin(), 1. - a.cos()], 0.); }
        assert!(t.length() < straight + 0.6, "{} {straight}", t.length());
    }

    #[test]
    fn bad_routes_are_refused() {
        assert!(Route::new(vec![], false, 0.5, 1.).is_none());
        assert!(Route::new(vec![[f32::NAN, 0.]], false, 0.5, 1.).is_none());
    }
}
