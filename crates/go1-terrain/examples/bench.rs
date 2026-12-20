//! Speed check: cargo run --release -p go1-terrain --example bench
use go1_terrain::{policy_grid, HeightMap, Pose};
use std::time::Instant;

fn main() {
    // 100 000 points on rough ground in front of the sensor (one dense stereo depth frame).
    let mut seed = 1u32;
    let mut rnd = move || { seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5; seed as f32 / u32::MAX as f32 };
    let pts: Vec<[f32; 3]> = (0..100_000).map(|_| [0.2 + 1.3 * rnd(), -1.0 + 2.0 * rnd(), -0.3 + 0.1 * rnd()]).collect();
    let pose = Pose::from_xyz_rpy([0.0, 0.0, 0.3], 0.0, 0.1, 0.0);
    let mut m = HeightMap::new(3.2, 0.04);
    let grid = policy_grid();
    let mut out = vec![0.0; grid.len()];
    let rounds = 200;
    let t = Instant::now();
    for i in 0..rounds {
        m.recenter(i as f32 * 0.005, 0.0);
        m.insert(&pts, &pose);
        m.sample([i as f32 * 0.005, 0.0, 0.28], 0.0, &grid, -1.0, &mut out);
    }
    let per = t.elapsed().as_secs_f64() / rounds as f64;
    println!("{} points: {:.0} us per frame, {:.0} M points/s, checksum {}", pts.len(), per * 1e6, pts.len() as f64 / per / 1e6, out.iter().sum::<f32>());
}
