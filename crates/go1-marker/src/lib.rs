//! Finds a printed marker in a camera picture and says where it is. No OpenCV: it runs on the Raspberry Pi in go1d.
//!
//! The marker is ArUco DICT_4X4_50: a black square with 4 x 4 cells inside, on white. The white edge must be at least one
//! cell wide. It hangs upright, so with the roll and pitch of the IMU only its place and its heading are unknown.
//!
//! `find`: corners and number, in the picture of go1-cam. `Lens`: pixel to direction, from the calibration file of `eye`.
//! `locate`: place and heading from the four directions.

mod find;
mod lens;

pub use find::{find, Found};
pub use lens::Lens;

pub type Vec3 = [f32; 3];

/// Outer side of the black square, m.
pub const SIZE: f32 = 0.36;
/// Largest error of a corner that still counts as this marker, rad. One pixel is about 0.008.
const WORST: f32 = 0.008;

/// A grey picture.
pub struct Picture { pub width: usize, pub height: usize, pub grey: Vec<u8> }

impl Picture {
    /// A JPEG of go1-cam. Other sizes are refused before they are decoded.
    pub fn from_jpeg(b: &[u8]) -> Option<Picture> {
        let mut d = jpeg_decoder::Decoder::new(b);
        d.read_info().ok()?;
        let i = d.info()?;
        let (width, height) = (i.width as usize, i.height as usize);
        if (width, height) != (lens::W, lens::H) { return None; }
        let p = d.decode().ok()?;
        let grey: Vec<u8> = match i.pixel_format {
            jpeg_decoder::PixelFormat::L8 => p,
            jpeg_decoder::PixelFormat::RGB24 => p.chunks_exact(3).map(|c| ((c[0] as u16 + 2 * c[1] as u16 + c[2] as u16) / 4) as u8).collect(),
            _ => return None,
        };
        (grey.len() == width * height).then_some(Picture { width, height, grey })
    }

    /// Brightness between the pixels. The place must be inside the picture.
    fn at(&self, x: f32, y: f32) -> f32 {
        let (i, j) = ((x.max(0.) as usize).min(self.width - 2), (y.max(0.) as usize).min(self.height - 2));
        let (a, b) = (x - i as f32, y - j as f32);
        let g = |i, j| self.grey[j * self.width + i] as f32;
        (g(i, j) * (1. - a) + g(i + 1, j) * a) * (1. - b) + (g(i, j + 1) * (1. - a) + g(i + 1, j + 1) * a) * b
    }
    fn holds(&self, p: [f32; 2]) -> bool { p[0] >= 0. && p[1] >= 0. && p[0] <= self.width as f32 - 1. && p[1] <= self.height as f32 - 1. }
}

/// The middle of the marker, m, and the heading of a robot that faces it. Frame: at the trunk, level, x along its heading.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Place { pub at: Vec3, pub heading: f32 }

/// `rays`: directions to the corners in the trunk frame, from the top left of the marker, clockwise. `eye`: the camera in
/// the trunk frame. None: this is not an upright square of that size, or its heading is not clear.
pub fn locate(rays: &[Vec3; 4], eye: Vec3, roll: f32, pitch: f32, size: f32) -> Option<Place> {
    let ((sr, cr), (sp, cp)) = (roll.sin_cos(), pitch.sin_cos());
    let level = |v: &Vec3| { let (y, z) = (cr * v[1] - sr * v[2], sr * v[1] + cr * v[2]); [cp * v[0] + sp * z, y, cp * z - sp * v[0]] };
    let eye = level(&eye);
    let rays = rays.map(|r| { let v = level(&r); let n = dot(&v, &v).sqrt(); v.map(|x| x / n) });
    let across = |r: &Vec3, v: Vec3| { let k = dot(r, &v); std::array::from_fn::<f32, 3, _>(|i| v[i] - k * r[i]) };
    // For a given heading the place is a linear problem: each corner must lie on its ray. m is the sum of the projections.
    let mut m = [[0f32; 3]; 3];
    for r in &rays { for i in 0..3 { for j in 0..3 { m[i][j] += (i == j) as u8 as f32 - r[i] * r[j]; } } }
    let inverse = invert(&m)?;
    let half = size / 2.;
    let fit = |heading: f32| {
        let (s, c) = heading.sin_cos();
        let corner = |k: usize| { let l = if k == 0 || k == 3 { half } else { -half }; [-s * l, c * l, if k < 2 { half } else { -half }] };
        let mut b = [0f32; 3];
        for (k, r) in rays.iter().enumerate() { let v = across(r, corner(k)); for i in 0..3 { b[i] -= v[i]; } }
        let at: Vec3 = std::array::from_fn(|i| dot(&inverse[i], &b));
        let e: f32 = rays.iter().enumerate().map(|(k, r)| { let o = corner(k); let v = across(r, std::array::from_fn(|i| at[i] + o[i])); dot(&v, &v) }).sum();
        (at, (e / 4. / dot(&at, &at)).sqrt())
    };
    // The error has one or two low points over the heading: a small square looks alike when turned left or right.
    const STEP: f32 = 0.05;
    let middle = rays.iter().map(|r| r[1]).sum::<f32>().atan2(rays.iter().map(|r| r[0]).sum());
    let e: Vec<f32> = (-28..=28).map(|i| fit(middle + i as f32 * STEP).1).collect();
    let mut low: Vec<(f32, f32)> = (1..e.len() - 1).filter(|&i| e[i] <= e[i - 1] && e[i] < e[i + 1]).map(|i| {
        let (mut a, mut b) = (middle + (i as f32 - 29.) * STEP, middle + (i as f32 - 27.) * STEP);
        for _ in 0..16 { let (p, q) = (a + (b - a) / 3., b - (b - a) / 3.); if fit(p).1 < fit(q).1 { b = q; } else { a = p; } }
        (fit((a + b) / 2.).1, (a + b) / 2.)
    }).collect();
    low.sort_by(|a, b| a.0.total_cmp(&b.0));
    let &(error, heading) = low.first()?;
    if error > WORST || low.get(1).is_some_and(|o| o.0 < 1.5 * error + 0.0005) { return None; }
    let at = fit(heading).0;
    (dot(&at, &rays[0]) > 0.).then(|| Place { at: std::array::from_fn(|i| at[i] + eye[i]), heading })
}

fn dot(a: &Vec3, b: &Vec3) -> f32 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }

fn invert(m: &[[f32; 3]; 3]) -> Option<[[f32; 3]; 3]> {
    let c = |i: usize, j: usize| {
        let (a, b, p, q) = ((i + 1) % 3, (i + 2) % 3, (j + 1) % 3, (j + 2) % 3);
        m[a][p] * m[b][q] - m[a][q] * m[b][p]
    };
    let d: f32 = (0..3).map(|j| m[0][j] * c(0, j)).sum();
    (d.is_finite() && d.abs() > 1e-6).then(|| std::array::from_fn(|i| std::array::from_fn(|j| c(j, i) / d)))
}

#[cfg(test)]
mod tests;
