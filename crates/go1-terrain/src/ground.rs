//! Ground map that knows how sure it is, for stereo points: their error grows with the square of the distance.
//!
//! Each cell keeps a height and its variance (one-dimensional Kalman filter). Near looks count more than far ones.
//! A look that contradicts the cell changes it only after three looks agree: one wrong match does nothing, a person
//! who steps in appears after three pictures.

use crate::Pose;

/// Error of one look, m: NOISE.0 + NOISE.1 * distance^2. Measured on the robot, 2026-12-24.
const NOISE: (f32, f32) = (0.012, 0.03);
/// More looks from one place do not remove its constant error: the variance stays above this part of one look's.
const CONSTANT: f32 = 0.15;
const AGREE: u8 = 3;

#[derive(Clone, Copy)]
struct Cell { h: f32, v: f32, looks: u8, other: f32, others: u8 }
const EMPTY: Cell = Cell { h: f32::NAN, v: 0., looks: 0, other: 0., others: 0 };

#[derive(Clone, Copy)]
struct Look { sum: f32, top: f32, low: f32, n: u32, scan: u32 }

pub struct GroundMap {
    n: i32,
    res: f32,
    ox: i32,
    oy: i32,
    cells: Vec<Cell>,
    looks: Vec<Look>,
    touched: Vec<(i32, i32, usize)>,
    scan: u32,
    /// Points higher than this above the body are ignored: ceiling, tables.
    pub max_above: f32,
}

impl GroundMap {
    /// `side` cells of `res` m.
    pub fn new(side: usize, res: f32) -> GroundMap {
        let n = side as i32;
        GroundMap {
            n, res, ox: -n / 2, oy: -n / 2, cells: vec![EMPTY; side * side],
            looks: vec![Look { sum: 0., top: 0., low: 0., n: 0, scan: 0 }; side * side], touched: vec![], scan: 0, max_above: 0.3,
        }
    }
    pub fn clear(&mut self) { self.cells.fill(EMPTY); }

    fn index(&self, cx: i32, cy: i32) -> Option<usize> {
        let inside = |c: i32, o: i32| c >= o && c < o + self.n;
        (inside(cx, self.ox) && inside(cy, self.oy)).then(|| (cx.rem_euclid(self.n) * self.n + cy.rem_euclid(self.n)) as usize)
    }
    fn cell(&self, v: f32) -> i32 { (v / self.res).floor() as i32 }

    /// Keep the robot in the middle. Cells that leave the map are forgotten, the others keep their place in memory.
    pub fn recenter(&mut self, x: f32, y: f32) {
        let (nx, ny) = (self.cell(x) - self.n / 2, self.cell(y) - self.n / 2);
        if (nx, ny) == (self.ox, self.oy) { return; }
        for cx in nx..nx + self.n { for cy in ny..ny + self.n {
            if self.index(cx, cy).is_none() { self.cells[(cx.rem_euclid(self.n) * self.n + cy.rem_euclid(self.n)) as usize] = EMPTY; }
        } }
        (self.ox, self.oy) = (nx, ny);
    }

    /// Sort the points of one picture into cells. Leaves (cell x, cell y, index) of each in `touched`.
    fn sort(&mut self, points: &[[f32; 3]], pose: &Pose) {
        if self.scan == u32::MAX { self.looks.iter_mut().for_each(|l| l.scan = 0); self.scan = 0; }
        self.scan += 1;
        self.touched.clear();
        for p in points {
            let w = pose.apply(p);
            if !w.iter().all(|v| v.is_finite()) || w[2] > pose.t[2] + self.max_above { continue; }
            let (cx, cy) = (self.cell(w[0]), self.cell(w[1]));
            let Some(i) = self.index(cx, cy) else { continue };
            let l = &mut self.looks[i];
            if l.scan != self.scan {
                *l = Look { sum: 0., top: f32::MIN, low: f32::MAX, n: 0, scan: self.scan };
                self.touched.push((cx, cy, i));
            }
            (l.sum, l.top, l.low, l.n) = (l.sum + w[2], l.top.max(w[2]), l.low.min(w[2]), l.n + 1);
        }
    }

    /// Height and variance of one look at a cell. Clearly two heights in it: the edge of something, its top counts.
    fn look(&self, (cx, cy, i): (i32, i32, usize), pose: &Pose) -> (f32, f32) {
        let l = &self.looks[i];
        let (dx, dy) = ((cx as f32 + 0.5) * self.res - pose.t[0], (cy as f32 + 0.5) * self.res - pose.t[1]);
        let s = NOISE.0 + NOISE.1 * (dx * dx + dy * dy);
        (if l.top - l.low > 0.10 + 2. * s { l.top } else { l.sum / l.n as f32 }, s * s)
    }

    /// Add the points of one picture of one camera.
    pub fn insert(&mut self, points: &[[f32; 3]], pose: &Pose) {
        self.sort(points, pose);
        for &t in &self.touched {
            let (z, s2) = self.look(t, pose);
            let c = &mut self.cells[t.2];
            let e = z - c.h;
            if c.looks == 0 { *c = Cell { h: z, v: s2, looks: 1, ..EMPTY }; continue; }
            if e * e > 9. * (c.v + s2) + 0.03 * 0.03 {
                c.others = if c.others > 0 && (z - c.other).abs() < 0.05 + 2. * s2.sqrt() { c.others + 1 } else { 1 };
                c.other = z;
                if c.others >= AGREE { *c = Cell { h: z, v: s2, looks: AGREE, ..EMPTY }; }
                continue;
            }
            let k = c.v / (c.v + s2);
            c.h += k * e;
            c.v = ((1. - k) * c.v).max(CONSTANT * s2).min(c.v);
            (c.looks, c.others) = (c.looks.saturating_add(1), 0);
        }
    }

    /// How much higher these points are than the map: the median over the cells that both know, or None with fewer
    /// than `least` such cells. Leg odometry drifts in height; this shows the drift on any ground.
    pub fn height_error(&mut self, points: &[[f32; 3]], pose: &Pose, least: usize) -> Option<f32> {
        self.sort(points, pose);
        let mut e: Vec<f32> = self.touched.iter().filter(|t| self.cells[t.2].looks > 1).map(|&t| self.look(t, pose).0 - self.cells[t.2].h).collect();
        if e.len() < least.max(1) { return None; }
        let k = e.len() / 2;
        Some(*e.select_nth_unstable_by(k, f32::total_cmp).1)
    }

    /// Height and its variance at a place, or None: never seen, or only once.
    pub fn at(&self, x: f32, y: f32) -> Option<(f32, f32)> {
        self.index(self.cell(x), self.cell(y)).map(|i| self.cells[i]).filter(|c| c.looks > 1).map(|c| (c.h, c.v))
    }

    /// One byte per cell, row by row in x: 0 unknown, else 128 + cm above `ref_z`, 1 to 255.
    pub fn encode_u8(&self, ref_z: f32, out: &mut Vec<u8>) {
        out.clear();
        for cx in self.ox..self.ox + self.n { for cy in self.oy..self.oy + self.n {
            let c = self.cells[self.index(cx, cy).unwrap()];
            out.push(if c.looks < 2 { 0 } else { (((c.h - ref_z) * 100.).round() + 128.).clamp(1., 255.) as u8 });
        } }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const RES: f32 = 0.05;
    fn floor(z: impl Fn(f32, f32) -> f32) -> Vec<[f32; 3]> {
        (0..60).flat_map(|i| (-20..20).map(move |j| (i as f32 * 0.025 + 0.31, j as f32 * 0.025 + 0.01))).map(|(x, y)| [x, y, z(x, y)]).collect()
    }
    fn still() -> Pose { Pose::from_xyz_rpy([0.; 3], 0., 0., 0.) }

    #[test]
    fn noise_averages_out_and_far_is_less_sure() {
        let mut m = GroundMap::new(80, RES);
        let mut seed = 1u32;
        for _ in 0..30 {
            let mut noise = || { seed = seed.wrapping_mul(1664525).wrapping_add(1013904223); (seed >> 16) as f32 / 65536. - 0.5 };
            let p: Vec<_> = floor(|_, _| -0.3).into_iter().map(|p| [p[0], p[1], p[2] + noise() * 0.1 * p[0] * p[0]]).collect();
            m.insert(&p, &still());
        }
        for x in [0.5, 1., 1.6] { assert!((m.at(x, 0.1).unwrap().0 + 0.3).abs() < 0.02); }
        assert!(m.at(1.6, 0.).unwrap().1 > 4. * m.at(0.5, 0.).unwrap().1);
    }

    #[test]
    fn one_wrong_look_does_nothing_three_change_it() {
        let mut m = GroundMap::new(80, RES);
        for _ in 0..5 { m.insert(&floor(|_, _| -0.3), &still()); }
        m.insert(&floor(|_, _| 0.1), &still());
        assert!((m.at(0.6, 0.).unwrap().0 + 0.3).abs() < 0.01);
        m.insert(&floor(|_, _| -0.3), &still());
        for _ in 0..3 { m.insert(&floor(|_, _| 0.1), &still()); }
        assert!((m.at(0.6, 0.).unwrap().0 - 0.1).abs() < 0.01);
    }

    #[test]
    fn a_single_look_is_not_ground() {
        let mut m = GroundMap::new(80, RES);
        m.insert(&floor(|_, _| -0.3), &still());
        assert!(m.at(0.6, 0.).is_none());
    }

    #[test]
    fn drift_is_seen_on_uneven_ground() {
        let mut m = GroundMap::new(80, RES);
        let hill = |x: f32, y: f32| 0.05 * (3. * x).sin() + 0.1 * y - 0.3;
        for _ in 0..3 { m.insert(&floor(hill), &still()); }
        let e = m.height_error(&floor(|x, y| hill(x, y) + 0.04), &still(), 40).unwrap();
        assert!((e - 0.04).abs() < 0.005, "{e}");
        assert!(m.height_error(&floor(hill)[..3], &still(), 40).is_none());
    }

    #[test]
    fn moving_keeps_what_stays_inside() {
        let mut m = GroundMap::new(80, RES);
        for _ in 0..2 { m.insert(&floor(|x, _| -0.1 * x), &still()); }
        let before = m.at(1.52, 0.02).unwrap().0;
        m.recenter(1.0, 0.);
        assert_eq!(m.at(1.52, 0.02).unwrap().0, before);
        m.recenter(2.7, 0.);
        assert!(m.at(0.52, 0.02).is_none());
        m.recenter(0., 0.);
        assert!(m.at(0.52, 0.02).is_none() && m.at(1.52, 0.02).is_some());
    }

    #[test]
    fn encoding() {
        let mut m = GroundMap::new(80, RES);
        for _ in 0..2 { m.insert(&floor(|_, _| -0.3), &still()); }
        let mut b = vec![];
        m.encode_u8(0., &mut b);
        assert_eq!((b.len(), b[(40 + 12) * 80 + 40], b[0]), (6400, 98, 0));
    }
}
