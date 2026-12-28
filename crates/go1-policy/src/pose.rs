//! Body poses for the tricks, with all four feet planted or one lifted: where the body is, against the standing pose, gives the 12 joint angles.

use crate::DEFAULT_Q;
use go1_nav::odom::{foot, ABD, HIP, LINK};
use go1_proto::policy::{Pose, BALANCES, LIFTS, TRICKS};

/// Joint angles for the body at `pose`: moved forward, left and up, m, then rolled, pitched (positive is nose down) and turned, rad.
pub fn joints(pose: Pose) -> [f32; 12] { joints_lifted(pose, 0, [0.; 3]) }

/// The same with the foot of `lifted` moved by `by`: forward, left and up, m.
fn joints_lifted(pose: Pose, lifted: usize, by: [f32; 3]) -> [f32; 12] {
    let [x, y, z, roll, pitch, yaw] = pose;
    let ((sr, cr), (sp, cp), (sy, cy)) = (roll.sin_cos(), pitch.sin_cos(), yaw.sin_cos());
    // Columns: the axes of the body in the frame of the standing body.
    let axes = [[cy * cp, sy * cp, -sp], [cy * sp * sr - sy * cr, sy * sp * sr + cy * cr, cp * sr], [cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr]];
    let mut q = [0.; 12];
    for leg in 0..4 {
        let at = foot(leg, std::array::from_fn(|i| DEFAULT_Q[leg * 3 + i])).0;
        let by = if leg == lifted { by } else { [0.; 3] };
        let from = [at[0] + by[0] - x, at[1] + by[1] - y, at[2] + by[2] - z];
        let p: [f32; 3] = std::array::from_fn(|i| (0..3).map(|k| axes[i][k] * from[k]).sum());
        let (front, side) = (if leg < 2 { 1. } else { -1. }, if leg % 2 == 0 { -1. } else { 1. });
        let (u, v, w) = (p[0] - front * HIP[0], p[1] - side * HIP[1], p[2]);
        // Side view after the hip roll: the foot is `u` ahead and `down` below the thigh joint.
        let down = (v * v + w * w - ABD * ABD).max(0.).sqrt();
        let half = (u.hypot(down) / (2. * LINK)).min(1.).acos();
        let lean = (-u).atan2(down);
        q[leg * 3..leg * 3 + 3].copy_from_slice(&[go1_nav::wrap(w.atan2(v) - (-down).atan2(side * ABD)), lean + half, -2. * half]);
    }
    q
}

/// How stiff the legs are `t` seconds into a trick: 0 as when standing, 1 on three legs. Soft legs give way there and it falls.
pub fn stiff(which: usize, t: f32) -> f32 {
    let Some((name, poses)) = TRICKS.get(which) else { return 0. };
    if !LIFTS.iter().any(|l| l.0 == *name) && !BALANCES.iter().any(|b| b.0 == *name) { return 0.; }
    let left = poses.iter().map(|p| p.1).sum::<f32>() - t;
    (t.min(left) / 0.5).clamp(0., 1.)
}

/// Joint angles `t` seconds into a trick. None: it is over.
pub fn trick(which: usize, t: f32) -> Option<[f32; 12]> {
    let (name, poses) = TRICKS.get(which)?;
    let (leg, places) = LIFTS.iter().find(|l| l.0 == *name).map_or((0, &[][..]), |l| l.1);
    let (mut from, mut foot, mut start) = ([0.; 6], [0.; 3], 0.);
    for (k, (to, secs)) in poses.iter().enumerate() {
        let place = places.get(k).copied().unwrap_or([0.; 3]);
        if t < start + secs {
            let x = (t - start) / secs;
            // No jerk at the ends of a move: speed and acceleration are zero there.
            let s = x * x * x * (10. - 15. * x + 6. * x * x);
            return Some(joints_lifted(std::array::from_fn(|i| from[i] + s * (to[i] - from[i])), leg, std::array::from_fn(|i| foot[i] + s * (place[i] - foot[i]))));
        }
        (from, foot, start) = (*to, place, start + secs);
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn no_move_is_the_standing_pose() {
        for (a, b) in joints([0.; 6]).iter().zip(&DEFAULT_Q) { assert!((a - b).abs() < 1e-3, "{a} {b}"); }
    }

    #[test]
    fn body_up_lowers_the_feet() {
        let q = joints([0.02, 0.01, 0.03, 0., 0., 0.]);
        for leg in 0..4 {
            let f = |q: &[f32; 12]| foot(leg, std::array::from_fn(|i| q[leg * 3 + i])).0;
            let (a, b) = (f(&DEFAULT_Q), f(&q));
            for (i, d) in [0.02, 0.01, 0.03].iter().enumerate() { assert!((a[i] - b[i] - d).abs() < 1e-3); }
        }
    }

    /// Every trick: inside the joint limits of go1-core with a margin, slow enough, and back in the standing pose.
    #[test]
    fn tricks_are_gentle() {
        let (low, high) = ([-0.75, -0.5, -2.6], [0.75, 3.5, -0.97]);
        for (n, (name, _)) in TRICKS.iter().enumerate() {
            let (mut last, mut k) = (DEFAULT_Q, 0);
            while let Some(q) = trick(n, k as f32 * 0.02) {
                for i in 0..12 {
                    assert!((low[i % 3]..=high[i % 3]).contains(&q[i]), "{name} joint {i}: {}", q[i]);
                    assert!((q[i] - last[i]).abs() / 0.02 < 4., "{name} joint {i} too fast: {}", (q[i] - last[i]) / 0.02);
                }
                (last, k) = (q, k + 1);
            }
            for (a, b) in last.iter().zip(&DEFAULT_Q) { assert!((a - b).abs() < 0.02, "{name} ends elsewhere"); }
        }
    }
}
