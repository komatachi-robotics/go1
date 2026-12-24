//! Robot-centred height map (2.5D elevation grid) from depth points.
//!
//! The grid is fixed in the odometry frame and scrolls with the robot, so cells keep
//! their data while the robot walks. No allocation after `new`; `insert` is one pass
//! over the points. A policy reads the terrain with `sample`: heights at fixed points
//! around the body, relative to the body, in the body's heading.
//!
//! Frames: x forward, y left, z up. Points given to `insert` are in the sensor frame;
//! `Pose` maps sensor to odometry frame.

pub mod depth;

pub mod ground;

#[derive(Clone, Copy, Debug)]
pub struct Pose {
    /// Row-major rotation, sensor to odometry frame.
    pub r: [f32; 9],
    pub t: [f32; 3],
}

impl Pose {
    pub fn from_xyz_rpy(t: [f32; 3], roll: f32, pitch: f32, yaw: f32) -> Pose {
        let (sr, cr) = roll.sin_cos();
        let (sp, cp) = pitch.sin_cos();
        let (sy, cy) = yaw.sin_cos();
        Pose {
            r: [
                cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
                sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
                -sp, cp * sr, cp * cr,
            ],
            t,
        }
    }
    #[inline(always)]
    pub fn apply(&self, p: &[f32; 3]) -> [f32; 3] {
        let r = &self.r;
        [
            r[0] * p[0] + r[1] * p[1] + r[2] * p[2] + self.t[0],
            r[3] * p[0] + r[4] * p[1] + r[5] * p[2] + self.t[1],
            r[6] * p[0] + r[7] * p[1] + r[8] * p[2] + self.t[2],
        ]
    }
}

pub struct HeightMap {
    n: usize,        // cells per side
    res: f32,        // metres per cell
    inv_res: f32,
    ox: i32,         // world cell index of grid cell (0, 0)
    oy: i32,
    h: Vec<f32>,     // fused height per cell, NaN = unknown
    scan: Vec<f32>,  // highest point of the current scan per cell
    seen: Vec<u32>,  // scan number that last touched the cell
    scan_no: u32,
    /// Points higher than this above the sensor origin are ignored (ceiling, people, tables).
    pub max_above_sensor: f32,
    /// Weight of a new scan against the stored height, 0..1.
    pub blend: f32,
}

impl HeightMap {
    /// `size_m` square side, `res` cell size. 3.2 m at 0.04 m gives 80 x 80 cells.
    pub fn new(size_m: f32, res: f32) -> HeightMap {
        let n = (size_m / res).round() as usize;
        HeightMap {
            n, res, inv_res: 1.0 / res,
            ox: -(n as i32) / 2, oy: -(n as i32) / 2,
            h: vec![f32::NAN; n * n], scan: vec![f32::NEG_INFINITY; n * n], seen: vec![0; n * n],
            scan_no: 0, max_above_sensor: 0.3, blend: 0.5,
        }
    }

    /// Forget all heights between independent frames, retaining scan buffers.
    /// insert advances the generation before reading any scratch cells.
    pub fn clear(&mut self) {
        self.h.fill(f32::NAN);
    }

    pub fn cells(&self) -> usize { self.n }
    pub fn resolution(&self) -> f32 { self.res }

    /// Ring-buffer index of a world cell, or None if it is outside the window.
    #[inline(always)]
    fn idx(&self, cx: i32, cy: i32) -> Option<usize> {
        let n = self.n as i32;
        let (dx, dy) = (cx - self.ox, cy - self.oy);
        if dx < 0 || dy < 0 || dx >= n || dy >= n {
            return None;
        }
        Some((cx.rem_euclid(n) * n + cy.rem_euclid(n)) as usize)
    }

    /// Keep the window centred on the robot. Cells that leave the window are cleared;
    /// all other cells stay where they are in memory.
    pub fn recenter(&mut self, x: f32, y: f32) {
        let n = self.n as i32;
        let nox = (x * self.inv_res).floor() as i32 - n / 2;
        let noy = (y * self.inv_res).floor() as i32 - n / 2;
        if (nox, noy) == (self.ox, self.oy) { return; }
        if (nox - self.ox).abs() >= n || (noy - self.oy).abs() >= n {
            self.h.fill(f32::NAN);
        } else {
            for cx in self.ox..self.ox + n {
                let gone_x = cx < nox || cx >= nox + n;
                for cy in self.oy..self.oy + n {
                    if gone_x || cy < noy || cy >= noy + n {
                        self.h[(cx.rem_euclid(n) * n + cy.rem_euclid(n)) as usize] = f32::NAN;
                    }
                }
            }
        }
        self.ox = nox;
        self.oy = noy;
    }

    /// Add one scan. Each cell takes the highest point of the scan, then blends it into the map.
    pub fn insert(&mut self, points: &[[f32; 3]], pose: &Pose) {
        if points.is_empty() { return; }
        if self.scan_no == u32::MAX {
            self.seen.fill(0);
            self.scan_no = 0;
        }
        self.scan_no += 1;
        if points.len() <= 128 {
            self.fuse::<128>(points, pose);
        } else {
            self.fuse::<0>(points, pose);
        }
    }

    /// How much higher this scan is than the map: the median over the cells that both know, or None with fewer
    /// than `least` such cells. Leg odometry drifts in height; this shows the drift on any ground.
    pub fn height_error(&mut self, points: &[[f32; 3]], pose: &Pose, least: usize) -> Option<f32> {
        if self.scan_no == u32::MAX {
            self.seen.fill(0);
            self.scan_no = 0;
        }
        self.scan_no += 1;
        // Highest point per cell, as in `insert`: comparing single points would be biased.
        let mut cells = Vec::with_capacity(points.len());
        for p in points {
            let w = pose.apply(p);
            if !w.iter().all(|v| v.is_finite()) || w[2] > pose.t[2] + self.max_above_sensor { continue; }
            let Some(i) = self.idx((w[0] * self.inv_res).floor() as i32, (w[1] * self.inv_res).floor() as i32) else { continue };
            if self.h[i].is_nan() { continue; }
            if self.seen[i] != self.scan_no {
                self.seen[i] = self.scan_no;
                self.scan[i] = w[2];
                cells.push(i);
            } else if w[2] > self.scan[i] { self.scan[i] = w[2]; }
        }
        if cells.len() < least.max(1) { return None; }
        let mut e: Vec<f32> = cells.iter().map(|&i| self.scan[i] - self.h[i]).collect();
        let k = e.len() / 2;
        Some(*e.select_nth_unstable_by(k, f32::total_cmp).1)
    }

    // Small scans keep a bounded list of affected cells on the stack. For
    // dense scans the compiler eliminates the list and its bookkeeping.
    fn fuse<const N: usize>(&mut self, points: &[[f32; 3]], pose: &Pose) {
        let mut touched = [0usize; N];
        let mut count = 0;
        let z_max = pose.t[2] + self.max_above_sensor;
        for p in points {
            let w = pose.apply(p);
            if !(w[2] <= z_max) || !w[2].is_finite() {
                continue; // also rejects NaN
            }
            let cx = (w[0] * self.inv_res).floor() as i32;
            let cy = (w[1] * self.inv_res).floor() as i32;
            let Some(i) = self.idx(cx, cy) else { continue };
            if self.seen[i] != self.scan_no {
                if N != 0 {
                    touched[count] = i;
                    count += 1;
                }
                self.seen[i] = self.scan_no;
                self.scan[i] = w[2];
            } else if w[2] > self.scan[i] {
                self.scan[i] = w[2];
            }
        }
        let mut blend_cell = |i: usize| {
            let old = self.h[i];
            self.h[i] = if old.is_nan() { self.scan[i] } else { old + self.blend * (self.scan[i] - old) };
        };
        if N != 0 {
            for &i in &touched[..count] { blend_cell(i); }
        } else {
            for (i, &seen) in self.seen.iter().enumerate() {
                if seen == self.scan_no { blend_cell(i); }
            }
        }
    }

    /// Height at a point in the odometry frame, NaN if unknown.
    #[inline]
    pub fn height(&self, x: f32, y: f32) -> f32 {
        let cx = (x * self.inv_res).floor() as i32;
        let cy = (y * self.inv_res).floor() as i32;
        self.idx(cx, cy).map_or(f32::NAN, |i| self.h[i])
    }

    /// Terrain as a policy reads it: for each (forward, left) offset in the body frame,
    /// the terrain height minus the body height. Unknown cells get `unknown`.
    pub fn sample(&self, body: [f32; 3], yaw: f32, offsets: &[[f32; 2]], unknown: f32, out: &mut [f32]) {
        let (s, c) = yaw.sin_cos();
        for (o, out) in offsets.iter().zip(out.iter_mut()) {
            let h = self.height(body[0] + c * o[0] - s * o[1], body[1] + s * o[0] + c * o[1]);
            *out = if h.is_nan() { unknown } else { h - body[2] };
        }
    }

    /// Compact form for the network: one byte per cell in the robot window, row by row
    /// from the lowest x. 0 = unknown, 1..=255 = height from -1.27 m to +1.27 m relative
    /// to `ref_z`, in steps of 1 cm.
    pub fn encode_u8(&self, ref_z: f32, out: &mut Vec<u8>) {
        out.clear();
        out.reserve(self.h.len());
        let n = self.n as i32;
        if n == 0 { return; }
        let x = self.ox.rem_euclid(n) as usize;
        let y = self.oy.rem_euclid(n) as usize;
        let (before, after) = self.h.split_at(x * self.n);
        for row in after.chunks_exact(self.n).chain(before.chunks_exact(self.n)) {
            for &h in row[y..].iter().chain(&row[..y]) {
                out.push(if h.is_nan() { 0 } else { (((h - ref_z) * 100.0).round().clamp(-127.0, 127.0) + 128.0) as u8 });
            }
        }
    }
}

/// The sample grid common in legged-robot training (legged_gym): 17 x 11 points,
/// 0.1 m apart, from -0.8 to 0.8 m forward and -0.5 to 0.5 m left.
pub fn policy_grid() -> Vec<[f32; 2]> {
    let mut v = Vec::with_capacity(17 * 11);
    for i in 0..17 {
        for j in 0..11 {
            v.push([-0.8 + 0.1 * i as f32, -0.5 + 0.1 * j as f32]);
        }
    }
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn height_error_finds_drift_on_rough_ground_with_a_new_obstacle() {
        let ground = |x: f32, y: f32| 0.1 * (3. * x).sin() + 0.05 * (5. * y).cos();
        let mut m = HeightMap::new(4., 0.05);
        let points: Vec<[f32; 3]> = (0..1600).map(|i| { let (x, y) = ((i % 40) as f32 * 0.05 - 0.975, (i / 40) as f32 * 0.05 - 0.975); [x, y, ground(x, y) - 0.3] }).collect();
        assert_eq!(m.height_error(&points, &Pose::from_xyz_rpy([0., 0., 0.3], 0., 0., 0.), 10), None);
        m.insert(&points, &Pose::from_xyz_rpy([0., 0., 0.3], 0., 0., 0.));
        let mut later = points.clone();
        for p in &mut later[..500] { p[2] += 0.25; } // something stands there now
        let e = m.height_error(&later, &Pose::from_xyz_rpy([0., 0., 0.34], 0., 0., 0.), 10).unwrap();
        assert!((e - 0.04).abs() < 1e-3, "{e}");
    }

    /// Points on a plane at height `z` over a rectangle, in the odometry frame.
    fn slab(x0: f32, x1: f32, y0: f32, y1: f32, z: f32) -> Vec<[f32; 3]> {
        let mut v = Vec::new();
        let (mut x, step) = (x0, 0.01);
        while x < x1 {
            let mut y = y0;
            while y < y1 {
                v.push([x, y, z]);
                y += step;
            }
            x += step;
        }
        v
    }
    const ID: Pose = Pose { r: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0], t: [0.0, 0.0, 0.0] };

    #[test]
    fn sees_a_10cm_step() {
        let mut m = HeightMap::new(3.2, 0.04);
        let mut pts = slab(-1.0, 1.0, -1.0, 1.0, 0.0);
        pts.extend(slab(0.5, 0.8, -0.2, 0.2, 0.10));
        m.insert(&pts, &ID);
        assert!(m.height(0.2, 0.0).abs() < 1e-6);
        assert!((m.height(0.6, 0.0) - 0.10).abs() < 1e-6);
        assert!(m.height(1.5, 0.0).is_nan());
        let mut out = [0.0; 2];
        m.sample([0.0, 0.0, 0.28], 0.0, &[[0.2, 0.0], [0.6, 0.0]], -1.0, &mut out);
        assert!((out[0] + 0.28).abs() < 1e-6 && (out[1] + 0.18).abs() < 1e-6);
    }

    #[test]
    fn sensor_tilt_is_removed() {
        // Sensor 0.3 m up, pitched 0.4 rad down. Ground points given in the sensor frame.
        let pose = Pose::from_xyz_rpy([0.0, 0.0, 0.3], 0.0, 0.4, 0.0);
        let (s, c) = 0.4f32.sin_cos();
        let pts: Vec<[f32; 3]> = slab(0.3, 1.0, -0.3, 0.3, -0.3).iter()
            .map(|w| [c * w[0] - s * w[2], w[1], s * w[0] + c * w[2]]).collect(); // inverse rotation
        let mut m = HeightMap::new(3.2, 0.04);
        m.insert(&pts, &pose);
        assert!(m.height(0.6, 0.0).abs() < 1e-4, "{}", m.height(0.6, 0.0));
    }

    #[test]
    fn ignores_ceiling_and_nan() {
        let mut m = HeightMap::new(3.2, 0.04);
        m.insert(&[[0.5, 0.0, 2.4], [0.5, 0.0, f32::NAN], [f32::NAN, 0.0, 0.0], [0.5, 0.0, 0.02]], &ID);
        assert!((m.height(0.5, 0.0) - 0.02).abs() < 1e-6);
    }

    #[test]
    fn scroll_keeps_data_and_clears_new_cells() {
        let mut m = HeightMap::new(3.2, 0.04);
        m.insert(&slab(0.5, 0.8, -0.2, 0.2, 0.10), &ID);
        m.recenter(1.0, 0.0); // robot walked 1 m forward
        assert!((m.height(0.6, 0.0) - 0.10).abs() < 1e-6);
        assert!(m.height(2.4, 0.0).is_nan()); // new area in front: unknown, not stale
        m.recenter(5.0, 0.0);
        assert!(m.height(0.6, 0.0).is_nan());
        m.recenter(0.0, 0.0);
        assert!(m.height(0.6, 0.0).is_nan()); // left the window: forgotten
    }

    #[test]
    fn sparse_scans_ignore_invalid_points_and_blend_once() {
        let mut m = HeightMap::new(3.2, 0.04);
        m.insert(&[[0., 0., f32::NEG_INFINITY]], &ID);
        assert!(m.height(0., 0.).is_nan());
        m.insert(&[[0., 0., 0.]], &ID);
        m.insert(&[[0., 0., 0.1], [0., 0., 0.2], [0., 0., 0.15]], &ID);
        m.insert(&[], &ID);
        assert_eq!(m.height(0., 0.), 0.1);
        m.insert(&[[0., 0., 0.]], &ID);
        assert_eq!(m.height(0., 0.), 0.05);
    }

    #[test]
    fn dense_and_sparse_agree_across_scan_counter_wrap() {
        let mut m = HeightMap::new(3.2, 0.04);
        m.insert(&[[0., 0., 0.2]], &ID);
        m.scan_no = u32::MAX;
        m.insert(&[[0., 0., 0.]; 129], &ID);
        assert_eq!(m.height(0., 0.), 0.1);
        m.insert(&[[0., 0., 0.2]; 128], &ID);
        assert_eq!(m.height(0., 0.), 0.15);
    }

    #[test]
    fn blend_follows_change() {
        let mut m = HeightMap::new(3.2, 0.04);
        m.insert(&[[0.5, 0.0, 0.0]], &ID);
        m.insert(&[[0.5, 0.0, 0.2]], &ID);
        assert!((m.height(0.5, 0.0) - 0.1).abs() < 1e-6);
    }

    #[test]
    fn ring_matches_signed_modulo_across_shifts() {
        for n in [1i32, 5, 6, 80] {
            let mut m = HeightMap::new(n as f32, 1.);
            let mut bytes = Vec::new();
            for (x,y) in [(0,0), (-1,2), (3,-4), (-121,-83), (125,66)] {
                m.recenter(x as f32, y as f32);
                for (i,h) in m.h.iter_mut().enumerate() { *h = (i % 100) as f32 / 100.; }
                m.encode_u8(0., &mut bytes);
                for dx in 0..n {
                    for dy in 0..n {
                        let (u,v) = (m.ox + dx, m.oy + dy);
                        let i = (u.rem_euclid(n)*n + v.rem_euclid(n)) as usize;
                        assert_eq!(m.idx(u,v), Some(i));
                        assert_eq!(bytes[(dx*n+dy) as usize], 128 + (i % 100) as u8);
                    }
                }
            }
        }
    }

    #[test]
    fn encode_round_trip() {
        let mut m = HeightMap::new(0.4, 0.04);
        m.insert(&[[0.02, 0.02, 0.10]], &ID);
        let mut b = Vec::new();
        m.encode_u8(0.0, &mut b);
        assert_eq!(b.len(), 100);
        assert_eq!(b[5 * 10 + 5], 138);
        assert_eq!(b.iter().filter(|&&x| x == 0).count(), 99);
    }
}
