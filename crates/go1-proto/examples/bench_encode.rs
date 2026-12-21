//! Offline timing for the entire 614-byte low-level encoder. No I/O in the timed loop.
use go1_proto::low::LowCmd;
use std::{hint::black_box, time::Instant};

fn main() {
    let mut cmd = LowCmd::default();
    let mut samples = [0u128; 101];
    for ns in &mut samples {
        let start = Instant::now();
        for i in 0..2000 {
            cmd.motors[0].q = i as f32 * 0.0001;
            black_box(black_box(&cmd).encode());
        }
        *ns = start.elapsed().as_nanos() / 2000;
    }
    samples.sort_unstable();
    println!(
        "LowCmd encode, ns/frame (2000-frame batches) median {} p99 {}",
        samples[50], samples[99]
    );
}
