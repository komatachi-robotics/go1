//! Position from a recording (GO1_RECORD of go1-policy): time, x, y, z, load of each foot, 50 lines per second.
//!   cargo run --release -p go1-nav --example replay -- walk.rec
use go1_nav::odom::{Odometry, Sample};
use go1_proto::core::{CoreState, OLD_STATE_LEN, STATE_LEN, STATE_MAGIC};

fn main() {
    let b = std::fs::read(std::env::args().nth(1).expect("file")).expect("read");
    let (mut o, mut last) = (Odometry::default(), None::<u32>);
    let len = if b[STATE_LEN..].starts_with(&STATE_MAGIC) { STATE_LEN } else { OLD_STATE_LEN };
    for (i, p) in b.chunks_exact(len).enumerate() {
        let s = CoreState::decode(p).expect("state packet");
        if let Some(t) = last {
            o.update(&Sample { quat: s.quat, gyro: s.gyro, accel: s.accel, q: &s.q, dq: &s.dq, tau: &s.tau }, s.tick.wrapping_sub(t) as f32 * 0.002);
        }
        last = Some(s.tick);
        let (p, l) = (o.position, o.load);
        if i % 10 == 0 { println!("{:.3} {:.4} {:.4} {:.4} {:.0} {:.0} {:.0} {:.0}", s.tick as f32 * 0.002, p[0], p[1], p[2], l[0], l[1], l[2], l[3]); }
    }
}
