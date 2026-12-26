//! Leg odometry. A foot that carries weight does not move, so the body moves against it.
//!
//! Joint torques tell which feet carry weight: the Go1's foot sensors are not needed. The accelerometer
//! fills the time between steps. Position drifts slowly with distance; heading is that of the IMU.

type V3 = [f32; 3];

pub const HIP: [f32; 2] = [0.1881, 0.04675];
pub const ABD: f32 = 0.08;
pub const LINK: f32 = 0.213;
const FOOT_R: f32 = 0.023;
const G: f32 = 9.81;
/// A foot counts from LOAD.0 newtons, fully from LOAD.1.
const LOAD: (f32, f32) = (15.0, 40.0);
/// Time constant of the correction by the legs, s.
const TAU: f32 = 0.03;
/// A foot this far from the expected speed counts a quarter, m/s. The torque that swings a leg looks like weight,
/// and a foot in the air moves forward: without this the distance came out 6 to 23 % short.
const DOUBT: f32 = 0.3;
/// Longer without weight on a foot than any jump, s: the robot lies or hangs. The accelerometer alone drifts away.
const AIR: f32 = 0.6;

fn add(a: V3, b: V3) -> V3 { std::array::from_fn(|i| a[i] + b[i]) }
fn scale(a: V3, k: f32) -> V3 { a.map(|v| v * k) }
fn dot(a: V3, b: V3) -> f32 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }
fn cross(a: V3, b: V3) -> V3 { [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]] }

/// Rotation matrix, body to world, from (w, x, y, z).
fn matrix(q: [f32; 4]) -> [V3; 3] {
    let [w, x, y, z] = q;
    [[1. - 2. * (y * y + z * z), 2. * (x * y - w * z), 2. * (x * z + w * y)],
     [2. * (x * y + w * z), 1. - 2. * (x * x + z * z), 2. * (y * z - w * x)],
     [2. * (x * z - w * y), 2. * (y * z + w * x), 1. - 2. * (x * x + y * y)]]
}
fn turn(r: &[V3; 3], v: V3) -> V3 { r.map(|row| dot(row, v)) }

/// Foot centre in the body frame and the three columns of its Jacobian. Legs: FR, FL, RR, RL.
pub fn foot(leg: usize, q: V3) -> (V3, [V3; 3]) {
    let (front, side) = (if leg < 2 { 1. } else { -1. }, if leg % 2 == 0 { -1. } else { 1. });
    let ((sa, ca), (sh, ch), (sk, ck)) = (q[0].sin_cos(), q[1].sin_cos(), (q[1] + q[2]).sin_cos());
    let (x, y, z) = (-LINK * (sh + sk), side * ABD, -LINK * (ch + ck));
    let roll = |x: f32, y: f32, z: f32| [x, y * ca - z * sa, y * sa + z * ca];
    let p = roll(x, y, z);
    let hip = [front * HIP[0], side * HIP[1], 0.];
    (add(p, hip), [[0., -p[2], p[1]], roll(z, 0., -x), roll(-LINK * ck, 0., LINK * sk)])
}

/// One measurement of the robot.
#[derive(Clone, Copy)]
pub struct Sample<'a> { pub quat: [f32; 4], pub gyro: V3, pub accel: V3, pub q: &'a [f32; 12], pub dq: &'a [f32; 12], pub tau: &'a [f32; 12] }

#[derive(Clone, Copy, Debug, Default)]
pub struct Odometry {
    /// World frame of the IMU: position, m, and speed, m/s.
    pub position: V3,
    pub velocity: V3,
    /// Weight on each foot, N, from the joint torques.
    pub load: [f32; 4],
    /// Time without weight on any foot, s.
    air: f32,
}

impl Odometry {
    pub fn update(&mut self, s: &Sample, dt: f32) {
        if !(dt > 0. && dt < 0.1) { return; }
        let r = matrix(s.quat);
        let up = r[2]; // world up, in the body frame
        let (mut sum, mut weight, mut loaded) = ([0f32; 3], 0f32, false);
        let a = add(turn(&r, s.accel), [0., 0., -G]);
        let expected = add(self.velocity, scale(a, dt));
        for leg in 0..4 {
            let at = |a: &[f32; 12]| -> V3 { [a[3 * leg], a[3 * leg + 1], a[3 * leg + 2]] };
            let (dq, tau) = (at(s.dq), at(s.tau));
            let (p, j) = foot(leg, at(s.q));
            // Force of the foot on the ground: J^T f = tau. The inverse of J^T has the cross products as columns.
            let det = dot(j[0], cross(j[1], j[2]));
            if det.abs() < 1e-4 { self.load[leg] = 0.; continue; } // straight leg
            let c = [cross(j[1], j[2]), cross(j[2], j[0]), cross(j[0], j[1])];
            let f = scale(add(add(scale(c[0], tau[0]), scale(c[1], tau[1])), scale(c[2], tau[2])), 1. / det);
            self.load[leg] = -dot(f, up);
            let w = ((self.load[leg] - LOAD.0) / (LOAD.1 - LOAD.0)).clamp(0., 1.);
            if w == 0. { continue; }
            let swing = add(add(scale(j[0], dq[0]), scale(j[1], dq[1])), scale(j[2], dq[2]));
            // The round foot rolls: its centre moves although the contact point does not.
            let (sa, ca) = s.q[3 * leg].sin_cos();
            let bend = dq[1] + dq[2];
            let spin = add(s.gyro, [dq[0], bend * ca, bend * sa]);
            let v = add(cross(spin, scale(up, FOOT_R)), scale(add(swing, cross(s.gyro, p)), -1.));
            let v = turn(&r, v);
            let e = add(v, scale(expected, -1.));
            let w = w / (1. + dot(e, e) / (DOUBT * DOUBT)).powi(2);
            loaded = true;
            sum = add(sum, scale(v, w));
            weight += w;
        }
        self.air = if loaded { 0. } else { self.air + dt };
        if self.air > AIR { self.velocity = [0.; 3]; return; }
        self.velocity = expected;
        if weight > 0. {
            let v = scale(sum, 1. / weight);
            let k = (dt / TAU * weight.min(1.)).min(1.);
            for i in 0..3 { self.velocity[i] += k * (v[i] - self.velocity[i]); }
        }
        self.position = add(self.position, scale(self.velocity, dt));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn jacobian_equals_differences() {
        for leg in 0..4 {
            let q = [0.2, 0.9, -1.6];
            let (p, j) = foot(leg, q);
            for i in 0..3 {
                let mut d = q;
                d[i] += 1e-3;
                let e = foot(leg, d).0;
                for k in 0..3 { assert!(((e[k] - p[k]) / 1e-3 - j[i][k]).abs() < 2e-3, "{leg} {i} {k}"); }
            }
        }
    }

    /// Standing still on four feet: a quarter of the weight each, no motion.
    #[test]
    fn standing_still() {
        let q: [f32; 12] = std::array::from_fn(|i| [0., 0.8, -1.6][i % 3]);
        let mut tau = [0f32; 12];
        for leg in 0..4 {
            let j = foot(leg, [0., 0.8, -1.6]).1;
            for i in 0..3 { tau[3 * leg + i] = dot(j[i], [0., 0., -30.]); }
        }
        let mut o = Odometry::default();
        let s = Sample { quat: [1., 0., 0., 0.], gyro: [0.; 3], accel: [0., 0., G], q: &q, dq: &[0.; 12], tau: &tau };
        for _ in 0..500 { o.update(&s, 0.002); }
        assert!(o.load.iter().all(|n| (n - 30.).abs() < 0.1), "{:?}", o.load);
        assert!(o.position.iter().all(|p| p.abs() < 1e-3), "{:?}", o.position);
    }

    /// Lying on the belly with a small error of the accelerometer, as on the real robot.
    #[test]
    fn lying_does_not_drift() {
        let q: [f32; 12] = std::array::from_fn(|i| [0., 1.2, -2.7][i % 3]);
        let mut o = Odometry::default();
        let s = Sample { quat: [1., 0., 0., 0.], gyro: [0.; 3], accel: [0.05, 0.1, G - 0.1], q: &q, dq: &[0.; 12], tau: &[0.; 12] };
        for _ in 0..30_000 { o.update(&s, 0.002); }
        assert!(o.position.iter().all(|p| p.abs() < 0.03) && o.velocity == [0.; 3], "{o:?}");
    }

    /// Three feet stand still. The fourth swings forward at 2 m/s and its torque looks like weight.
    #[test]
    fn swinging_foot_does_not_count() {
        let q = [0f32, 0.8, -1.6];
        let j = foot(0, q).1;
        let tau: [f32; 12] = std::array::from_fn(|i| dot(j[i % 3], [0., 0., -30.]));
        let mut dq = [0f32; 12];
        dq[1] = 2. / j[1][0];
        let q12: [f32; 12] = std::array::from_fn(|i| q[i % 3]);
        let mut o = Odometry::default();
        let s = Sample { quat: [1., 0., 0., 0.], gyro: [0.; 3], accel: [0., 0., G], q: &q12, dq: &dq, tau: &tau };
        for _ in 0..500 { o.update(&s, 0.002); }
        assert!(o.velocity[0].abs() < 0.02, "{:?}", o.velocity);
    }

    /// All feet swing back at 0.5 m/s under load: the body goes forward at that speed.
    #[test]
    fn feet_backward_body_forward() {
        let q = [0f32, 0.8, -1.6];
        let mut tau = [0f32; 12];
        let mut dq = [0f32; 12];
        for leg in 0..4 {
            let j = foot(leg, q).1;
            // dq for a foot speed of (-v, 0, 0), in the leg's plane.
            let (a, b, c, d) = (j[1][0], j[2][0], j[1][2], j[2][2]);
            let det = a * d - b * c;
            (dq[3 * leg + 1], dq[3 * leg + 2]) = (-0.5 * d / det, 0.5 * c / det);
            for i in 0..3 { tau[3 * leg + i] = dot(j[i], [0., 0., -30.]); }
        }
        let q12: [f32; 12] = std::array::from_fn(|i| q[i % 3]);
        let mut o = Odometry::default();
        let s = Sample { quat: [1., 0., 0., 0.], gyro: [0.; 3], accel: [0., 0., G], q: &q12, dq: &dq, tau: &tau };
        for _ in 0..500 { o.update(&s, 0.002); }
        let roll = FOOT_R * (dq[1] + dq[2]);
        assert!((o.velocity[0] - 0.5 - roll).abs() < 0.01, "{:?} {roll}", o.velocity);
    }
}
