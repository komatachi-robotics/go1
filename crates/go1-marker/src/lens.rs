//! The calibration file that cameras/make_maps.py writes for `eye`, used the other way round: pixel to direction.

use crate::Vec3;

/// Picture of go1-cam: the left eye, two pixels of the camera to one.
pub(crate) const W: usize = 464;
pub(crate) const H: usize = 400;
/// The straightened view of `eye`, and the raw picture with both eyes.
const VIEW: (usize, usize) = (464, 200);
const RAW_W: u32 = 1856;
const HEAD: usize = 4 + 4 + 3 * 4 + 12 * 4 + 16;

pub struct Lens {
    focal: [f32; 2],
    /// Camera to trunk, row by row, and the place of the camera in the trunk frame, m.
    turn: [f32; 9],
    pub at: Vec3,
    /// For each pixel of the straight view its place in the picture.
    table: Vec<[f32; 2]>,
}

impl Lens {
    pub fn read(b: &[u8]) -> Option<Lens> {
        let cells = VIEW.0 * VIEW.1;
        if b.len() != HEAD + 8 * cells || &b[..4] != b"EYE1" { return None; }
        let f = |i: usize| f32::from_le_bytes(b[4 * i..4 * i + 4].try_into().unwrap());
        // The second table is the left eye, in the right half of the raw picture.
        let table = b[HEAD + 4 * cells..].chunks_exact(4).map(|e| {
            let e = u32::from_le_bytes(e.try_into().unwrap());
            let (u, v) = ((e >> 10) % RAW_W, (e >> 10) / RAW_W);
            let part = |k: u32| (k & 31) as f32 / 32.;
            [(u as f32 + part(e) - (RAW_W / 2) as f32 - 0.5) / 2., (v as f32 + part(e >> 5) - 0.5) / 2.]
        }).collect();
        let l = Lens { focal: [f(3), f(4)], turn: std::array::from_fn(|i| f(5 + i)), at: std::array::from_fn(|i| f(14 + i)), table };
        (l.focal.iter().all(|v| *v > 10.) && l.turn.iter().chain(&l.at).all(|v| v.is_finite() && v.abs() < 1.1)).then_some(l)
    }

    /// Place in the picture of a point of the straight view.
    fn bend(&self, x: f32, y: f32) -> [f32; 2] {
        let (i, j) = ((x as usize).min(VIEW.0 - 2), (y as usize).min(VIEW.1 - 2));
        let (a, b) = (x - i as f32, y - j as f32);
        let t = |i: usize, j: usize, k: usize| self.table[j * VIEW.0 + i][k];
        std::array::from_fn(|k| (t(i, j, k) * (1. - a) + t(i + 1, j, k) * a) * (1. - b) + (t(i, j + 1, k) * (1. - a) + t(i + 1, j + 1, k) * a) * b)
    }

    /// Direction of a pixel in the trunk frame. None: outside the straight view, about 46 degrees to each side.
    pub fn ray(&self, pixel: [f32; 2]) -> Option<Vec3> {
        const D: f32 = 6.;
        let (w, h) = (VIEW.0 as f32 - 1., VIEW.1 as f32 - 1.);
        let (mut x, mut y) = (w / 2., h / 2.);
        for _ in 0..12 {
            let p = self.bend(x, y);
            let e = [pixel[0] - p[0], pixel[1] - p[1]];
            if e[0].hypot(e[1]) < 0.02 {
                let v = [(x - w / 2.) / self.focal[0], (y - h / 2.) / self.focal[1], 1.];
                return Some(std::array::from_fn(|i| (0..3).map(|j| self.turn[3 * i + j] * v[j]).sum()));
            }
            let (x0, x1, y0, y1) = ((x - D).max(0.), (x + D).min(w), (y - D).max(0.), (y + D).min(h));
            let (a, b, c, d) = (self.bend(x0, y), self.bend(x1, y), self.bend(x, y0), self.bend(x, y1));
            let (ux, uy) = ([(b[0] - a[0]) / (x1 - x0), (b[1] - a[1]) / (x1 - x0)], [(d[0] - c[0]) / (y1 - y0), (d[1] - c[1]) / (y1 - y0)]);
            let k = ux[0] * uy[1] - ux[1] * uy[0];
            if !(k.abs() > 1e-6) { return None; }
            (x, y) = ((x + (e[0] * uy[1] - e[1] * uy[0]) / k).clamp(0., w), (y + (ux[0] * e[1] - ux[1] * e[0]) / k).clamp(0., h));
        }
        None
    }
}

/// Tests draw with it: the pixel of a direction in the trunk frame.
#[cfg(test)]
impl Lens {
    pub fn pixel(&self, v: Vec3) -> Option<[f32; 2]> {
        let c: Vec3 = std::array::from_fn(|j| (0..3).map(|i| self.turn[3 * i + j] * v[i]).sum());
        let (w, h) = (VIEW.0 as f32 - 1., VIEW.1 as f32 - 1.);
        let (x, y) = (w / 2. + self.focal[0] * c[0] / c[2], h / 2. + self.focal[1] * c[1] / c[2]);
        (c[2] > 0. && x >= 0. && y >= 0. && x <= w && y <= h).then(|| self.bend(x, y))
    }
}
