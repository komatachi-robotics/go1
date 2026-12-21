//! Offline benchmark of a stationary 80x80 grid, with recentering each scan.
use go1_terrain::{HeightMap, Pose};
use std::{hint::black_box, time::Instant};

fn main() {
    let pose = Pose::from_xyz_rpy([0.; 3], 0., 0., 0.);
    for side in [8, 80] {
        let mut map = HeightMap::new(3.2, 0.04);
        let points: Vec<_> = (0..side * side)
            .map(|i| {
                [
                    (i / side) as f32 * 0.04 - 1.58,
                    (i % side) as f32 * 0.04 - 1.58,
                    0.12,
                ]
            })
            .collect();
        let mut batches = [0; 31];
        for ns in &mut batches {
            let start = Instant::now();
            for _ in 0..200 {
                map.recenter(black_box(0.), black_box(0.));
                map.insert(black_box(&points), black_box(&pose));
                black_box(&map);
            }
            *ns = start.elapsed().as_nanos() / 200;
        }
        batches.sort_unstable();
        println!("{} points, median {} ns/scan", points.len(), batches[15]);
    }
}
