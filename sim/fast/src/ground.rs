//! Broken ground for training: a tile that repeats without a seam, so a robot never walks off it.

use crate::Rng;

/// Cells of one tile, their size in m, and cells of the whole field (two tiles).
pub const TILE: usize = 80;
pub const CELL: f64 = 0.04;
pub const SIDE: usize = 2 * TILE + 1;
pub const PERIOD: f64 = TILE as f64 * CELL;
/// Depth of the field below height 0, m. Heights go from -DEEP to 1 - DEEP.
pub const DEEP: f64 = 0.35;

pub struct Ground { h: Vec<f32>, pub flat: bool }

impl Ground {
    pub fn new() -> Ground { Ground { h: vec![0.; TILE * TILE], flat: true } }

    /// New random ground. `hard` 0..1 scales every height; one tile in four stays flat.
    pub(crate) fn make(&mut self, r: &mut Rng, hard: f64) {
        self.h.fill(0.);
        let kind = r.unit();
        self.flat = kind < 0.25 || hard <= 0.;
        if self.flat { return; }
        let set = |h: &mut Vec<f32>, f: &mut dyn FnMut(usize, usize) -> f64| for y in 0..TILE { for x in 0..TILE { h[y * TILE + x] += f(x, y) as f32; } };
        let blocks = |r: &mut Rng, size: usize, top: f64| -> Vec<f64> { (0..(TILE / size).pow(2)).map(|_| r.range(0., top)).collect() };
        if kind < 0.45 {
            // Hills up to 15 degrees.
            let (a, b) = (r.range(0.04, 0.14) * hard, r.range(0., 0.06) * hard);
            let (p, q) = (r.unit() * 6.28, r.unit() * 6.28);
            let k = std::f64::consts::TAU / TILE as f64;
            set(&mut self.h, &mut |x, y| a * (k * x as f64 + p).sin() + b * (k * y as f64 + q).sin());
        } else if kind < 0.65 {
            // Blocks, as rubble and kerbs.
            let size = [8, 10, 16][(r.unit() * 3.) as usize % 3];
            let b = blocks(r, size, 0.12 * hard);
            set(&mut self.h, &mut |x, y| b[y / size * (TILE / size) + x / size]);
        } else if kind < 0.85 {
            // Stairs up and down, 5 steps of 32 cm. Along x or y.
            let (step, along_x) = (r.range(0.03, 0.115) * hard, r.unit() < 0.5);
            set(&mut self.h, &mut |x, y| { let i = if along_x { x } else { y } / 8; step * if i < 5 { i } else { 10 - i } as f64 });
        } else {
            // Narrow trenches and holes: a foot can fall in, the body cannot.
            let (wide, deep) = (1 + (r.range(0.5, 3.) * hard).round() as usize, r.range(0.08, 0.3) * hard);
            let (gap, cross) = ([20, 40][(r.unit() * 2.) as usize % 2], r.unit() < 0.3);
            set(&mut self.h, &mut |x, y| if x % gap < wide || cross && y % gap < wide { -deep } else { 0. });
        }
        // Stones and mud on top of everything.
        let top = 0.05 * hard * r.unit();
        let b = blocks(r, 2, top);
        set(&mut self.h, &mut |x, y| b[y / 2 * (TILE / 2) + x / 2]);
    }

    /// Fill MuJoCo's field, which spans -PERIOD to PERIOD.
    pub fn write(&self, out: &mut [f32]) {
        assert_eq!(out.len(), SIDE * SIDE);
        for y in 0..SIDE { for x in 0..SIDE { out[y * SIDE + x] = self.h[y % TILE * TILE + x % TILE] + DEEP as f32; } }
    }

    /// Height at a point, m, between the four nearest cells.
    pub fn at(&self, x: f64, y: f64) -> f64 {
        if self.flat { return 0.; }
        let (u, v) = (x.rem_euclid(PERIOD) / CELL, y.rem_euclid(PERIOD) / CELL);
        let (i, j) = (u as usize, v as usize);
        let (a, b) = (u - i as f64, v - j as f64);
        let h = |i: usize, j: usize| self.h[j % TILE * TILE + i % TILE] as f64;
        (h(i, j) * (1. - a) + h(i + 1, j) * a) * (1. - b) + (h(i, j + 1) * (1. - a) + h(i + 1, j + 1) * a) * b
    }

    /// Highest ground within `r` m. A foot in the air must clear this.
    pub fn top(&self, x: f64, y: f64, r: f64) -> f64 {
        [(0., 0.), (r, 0.), (-r, 0.), (0., r), (0., -r)].iter().map(|(a, b)| self.at(x + a, y + b)).fold(f64::MIN, f64::max)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn repeats_without_a_seam_and_stays_in_range() {
        let (mut g, mut r, mut rough) = (Ground::new(), Rng(12345), 0);
        let mut field = vec![0f32; SIDE * SIDE];
        for _ in 0..200 {
            g.make(&mut r, 1.);
            g.write(&mut field);
            assert!(field.iter().all(|h| (0.02..1.0).contains(h)));
            for i in 0..SIDE { assert_eq!(field[i * SIDE], field[i * SIDE + SIDE - 1]); }
            assert!((g.at(0.7, -0.3) - g.at(0.7 + PERIOD, -0.3 - PERIOD)).abs() < 1e-6);
            // The field starts at -PERIOD, so a cell and `at` must agree.
            let (x, y) = (37, 101);
            assert!((g.at(x as f64 * CELL - PERIOD, y as f64 * CELL - PERIOD) - (field[y * SIDE + x] as f64 - DEEP)).abs() < 1e-3);
            rough += !g.flat as u32;
        }
        assert!((120..180).contains(&rough), "{rough}");
    }
}
