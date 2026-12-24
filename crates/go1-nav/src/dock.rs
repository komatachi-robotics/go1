//! The last half metre to a station with a marker. Far away a normal route leads there, with its last point moved to where
//! the marker says it is. Near it the robot keeps its nose to the marker and walks sideways if needed.

use crate::{route::Point, wrap};
use std::collections::VecDeque;

/// The marker may be this far from the ordered place, m: the order is rough and the legs measure wrong.
const JUMP: f32 = 1.5;
/// Of the last KEEP sightings at least LEAST must agree within SPREAD, m and rad.
const KEEP: usize = 9;
const LEAST: usize = 4;
const SPREAD: (f32, f32) = (0.3, 0.35);
/// Docking begins at this distance, m.
const NEAR: f32 = 0.5;
/// There, walking on the spot: m and rad, for STILL seconds.
const THERE: (f32, f32) = (0.02, 0.03);
const STILL: f32 = 0.4;
/// Setting the feet moves the robot 3 to 5 cm and turns it up to 5 degrees. So it stands for SETTLE seconds and measures again.
/// Farther off than FINE, m and rad, it walks there again, TRIES times in all.
const SETTLE: f32 = 1.6;
const FINE: (f32, f32) = (0.07, 0.045);
const TRIES: u8 = 3;
/// After this time, s, or the last try the place reached must do, if it is within GOOD, m and rad.
const LONG: f32 = 15.;
const GOOD: (f32, f32) = (0.1, 0.087);
/// Search: one turn on the spot at this rate, rad/s, and the longest time for it, s.
const LOOK: f32 = 0.35;
const LOOK_S: f32 = 30.;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Step {
    /// Not near: follow the route.
    Far,
    /// Speed forward and left, m/s, and turn, rad/s.
    Go([f32; 3]),
    /// Stand, until `settling` ends.
    Stand,
    Arrived,
    Missed,
}

/// `id`: number of the marker. `told`: the ordered place. `search`: look around there if the marker was not seen.
/// `look`: heading of the last step, angle turned and time of the search, once it began.
pub struct Dock { pub id: u8, search: bool, look: Option<(f32, f32, f32)>, told: Point, seen: VecDeque<[f32; 3]>, place: Option<[f32; 3]>, time: f32, still: f32, settle: Option<f32>, tries: u8 }

impl Dock {
    pub fn new(id: u8, told: Point, search: bool) -> Dock { Dock { id, search, look: None, told, seen: VecDeque::new(), place: None, time: 0., still: 0., settle: None, tries: 0 } }

    /// One sighting: where the robot should stand, x and y, m, and its heading there. False: too far from the ordered place.
    pub fn add(&mut self, p: [f32; 3]) -> bool {
        if !p.iter().all(|v| v.is_finite()) || (p[0] - self.told[0]).hypot(p[1] - self.told[1]) > JUMP { return false; }
        if self.seen.len() == KEEP { self.seen.pop_front(); }
        self.seen.push_back(p);
        // The middle value: a single wrong sighting changes nothing.
        let first = self.seen[0][2];
        let middle = |f: &dyn Fn(&[f32; 3]) -> f32| { let mut v: Vec<f32> = self.seen.iter().map(f).collect(); v.sort_by(f32::total_cmp); (v[(v.len() - 1) / 2] + v[v.len() / 2]) / 2. };
        let m = [middle(&|s| s[0]), middle(&|s| s[1]), wrap(first + middle(&|s| wrap(s[2] - first)))];
        let agree = self.seen.iter().filter(|s| (s[0] - m[0]).hypot(s[1] - m[1]) < SPREAD.0 && wrap(s[2] - m[2]).abs() < SPREAD.1).count();
        // The old place stays when the sightings disagree.
        if agree >= LEAST && 3 * agree >= 2 * self.seen.len() { self.place = Some(m); }
        true
    }

    /// Where the robot should stand, and its heading. None: the marker was not seen well enough yet.
    pub fn place(&self) -> Option<[f32; 3]> { self.place }

    /// The robot sets its feet: let it stand. Call it before `step`.
    pub fn settling(&mut self, dt: f32) -> bool {
        if let Some(t) = &mut self.settle { *t -= dt; }
        self.settle.is_some_and(|t| t > 0.)
    }

    /// The robot is at the ordered place. True: the marker was not seen, and `step` looks for it now.
    pub fn look_around(&mut self, yaw: f32) -> bool {
        let go = self.search && self.place.is_none() && self.look.is_none();
        if go { self.look = Some((yaw, 0., 0.)); }
        go
    }

    /// `free`: how far the robot can go in a direction of its body, m.
    pub fn step(&mut self, p: Point, yaw: f32, free: impl Fn([f32; 2]) -> f32, dt: f32) -> Step {
        let Some(to) = self.place else {
            let Some((last, angle, time)) = &mut self.look else { return Step::Far };
            (*last, *angle, *time) = (yaw, *angle + wrap(yaw - *last), *time + dt);
            return if *angle < std::f32::consts::TAU && *time < LOOK_S { Step::Go([0., 0., LOOK]) } else { Step::Arrived };
        };
        let (dx, dy, turn) = (to[0] - p[0], to[1] - p[1], wrap(to[2] - yaw));
        let away = dx.hypot(dy);
        if away > if self.time > 0. { 1.5 * NEAR } else { NEAR } { (self.time, self.still) = (0., 0.); return Step::Far; }
        self.time += dt;
        self.still = if away < THERE.0 && turn.abs() < THERE.1 { self.still + dt } else { 0. };
        let end = |ok: bool| if ok { Step::Arrived } else { Step::Missed };
        let good = away < GOOD.0 && turn.abs() < GOOD.1;
        if self.settle.take().is_some() {
            self.tries += 1;
            if away < FINE.0 && turn.abs() < FINE.1 { return Step::Arrived; }
            if self.tries >= TRIES { return end(good); }
            (self.time, self.still) = (dt, 0.);
        }
        if self.still > STILL { self.settle = Some(SETTLE); return Step::Stand; }
        if self.time > LONG { return end(good); }
        let (s, c) = yaw.sin_cos();
        let ahead = [(c * dx + s * dy) / away.max(1e-3), (c * dy - s * dx) / away.max(1e-3)];
        // Below 0.1 m/s the gait does not advance well.
        let speed = if away < THERE.0 { 0.8 * away } else { (0.8 * away).clamp(0.1, 0.25) }.min(crate::plan::safe_speed(free(ahead)));
        Step::Go([speed * ahead[0], speed * ahead[1], (1.5 * turn).clamp(-0.6, 0.6)])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sure(p: [f32; 3]) -> Dock { let mut d = Dock::new(7, [12., 0.], false); for _ in 0..LEAST { assert!(d.add(p)); } d }

    #[test]
    fn a_few_sightings_must_agree() {
        let mut d = Dock::new(7, [12., 0.], false);
        for i in 0..LEAST { assert_eq!(d.place(), None, "{i}"); d.add([12.5, 0.1, 3.14]); }
        assert_eq!(d.place(), Some([12.5, 0.1, 3.14]));
        for x in [13.4, 11., 12.5] { d.add([x, 0.1, -3.14]); }
        let p = d.place().unwrap();
        assert!((p[0] - 12.5).abs() < 0.01 && p[2].abs() > 3.13, "{p:?}");
    }

    #[test]
    fn a_marker_at_another_place_is_refused() {
        let mut d = sure([12.4, 0., 0.]);
        for p in [[14., 0., 0.], [12., -2., 0.], [f32::NAN, 0., 0.]] { for _ in 0..KEEP { assert!(!d.add(p)); } }
        assert_eq!(d.place(), Some([12.4, 0., 0.]));
        // Sightings all over the place give no place.
        let mut d = Dock::new(7, [12., 0.], false);
        for i in 0..20 { d.add([12. + (i % 5) as f32 * 0.5 - 1., 0., 0.]); }
        assert_eq!(d.place(), None);
    }

    #[test]
    fn it_ends_at_the_place_with_the_heading() {
        for start in [[-0.4, 0.2, 0.6], [0.3, 0.3, -1.], [0.1, -0.4, 3.]] {
            let (mut d, mut p, mut v) = (sure([12.4, 0.1, 0.2]), [12.4 + start[0], 0.1 + start[1], start[2]], [0f32; 3]);
            let (mut n, mut stood) = (0, 0);
            loop {
                if d.settling(0.02) { n += 1; continue; }
                match d.step([p[0], p[1]], p[2], |_| f32::INFINITY, 0.02) {
                    Step::Go(w) => for i in 0..3 { v[i] += (w[i] - v[i]) * 0.1; },
                    // Setting the feet turns it, the first time too much.
                    Step::Stand => { stood += 1; v = [0.; 3]; p[2] -= if stood == 1 { 0.08 } else { 0.01 }; }
                    end => { assert_eq!(end, Step::Arrived); break; }
                }
                let (s, c) = p[2].sin_cos();
                p = [p[0] + (c * v[0] - s * v[1]) * 0.02, p[1] + (s * v[0] + c * v[1]) * 0.02, p[2] + v[2] * 0.02];
                n += 1;
                assert!(n < 1200, "{p:?}");
            }
            assert!((p[0] - 12.4).hypot(p[1] - 0.1) < 0.04 && (p[2] - 0.2).abs() < 0.045 && stood == 2, "{p:?} {stood}");
        }
    }

    #[test]
    fn looks_around_once() {
        let mut d = Dock::new(7, [12., 0.], true);
        let step = |d: &mut Dock, yaw: f32| d.step([12.2, 0.], wrap(yaw), |_| f32::INFINITY, 0.02); // it drifts while it turns
        assert_eq!(step(&mut d, 3.), Step::Far);
        assert!(d.look_around(3.));
        let mut yaw = 3f32;
        while let Step::Go(v) = step(&mut d, yaw) { yaw += v[2] * 0.02; }
        assert_eq!(step(&mut d, yaw), Step::Arrived);
        assert!((yaw - 3. - std::f32::consts::TAU).abs() < 0.02 && !d.look_around(yaw), "{yaw}");
        let mut d = Dock::new(7, [12., 0.], true);
        d.look_around(0.);
        assert!((0..2000).any(|_| step(&mut d, 0.) == Step::Arrived), "a robot that cannot turn");
        assert!(!Dock::new(7, [12., 0.], false).look_around(0.));
    }

    #[test]
    fn far_or_in_the_way() {
        assert_eq!(sure([12., 0., 0.]).step([11., 0.], 0., |_| f32::INFINITY, 0.02), Step::Far);
        assert_eq!(Dock::new(7, [12., 0.], false).step([12., 0.], 0., |_| f32::INFINITY, 0.02), Step::Far);
        let mut d = sure([12., 0., 0.]);
        assert_eq!(d.step([11.7, 0.], 0., |_| 0., 0.02), Step::Go([0., 0., 0.]));
        assert_eq!((0..1000).map(|_| d.step([11.7, 0.], 0., |_| 0., 0.02)).last(), Some(Step::Missed));
    }
}
