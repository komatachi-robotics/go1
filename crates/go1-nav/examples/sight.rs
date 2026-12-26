//! What stopped the robot? Replays the camera points of a run through the ground map and the obstacle stop of go1d.
//!   cargo run --release -p go1-nav --example sight -- points.bin robot.rec SHIFT
//! points.bin: tools/points.py. robot.rec: GO1_RECORD of go1-policy. SHIFT: start of the recording on the clock of the points, s.
//! Prints ten times per second: time, way walked, free way ahead, ground seen ahead, m, the allowed speed, m/s, and the nearest
//! cell in the way (forward, left). GOAL=1.0,0: also the point the planner steers to, and how far that is to the left, degrees.
use go1_nav::{odom::{Odometry, Sample}, plan::{free, safe_speed, seen, Planner, View, Way}};
use go1_proto::{core::{CoreState, STATE_LEN}, points};
use go1_terrain::{ground::GroundMap, Pose};

fn main() {
    let arg: Vec<String> = std::env::args().skip(1).collect();
    let (cloud, rec, shift): (_, _, f64) = (std::fs::read(&arg[0]).unwrap(), std::fs::read(&arg[1]).unwrap(), arg[2].parse().unwrap());
    // Pose at each 2 ms.
    let (mut o, mut track, mut up, mut still) = (Odometry::default(), vec![], false, 0);
    for p in rec.chunks_exact(STATE_LEN) {
        let s = CoreState::decode(p).expect("state packet");
        o.update(&Sample { quat: s.quat, gyro: s.gyro, accel: s.accel, q: &s.q, dq: &s.dq, tau: &s.tau }, 0.002);
        let [w, x, y, z] = s.quat;
        let rpy = [(2. * (w * x + y * z)).atan2(1. - 2. * (x * x + y * y)), (2. * (w * y - z * x)).clamp(-1., 1.).asin(), (2. * (w * z + x * y)).atan2(1. - 2. * (y * y + z * z))];
        // go1d starts its map when the robot has stood up: knees open and all joints still for 0.2 s. It ends when they fold.
        let open = s.q.iter().skip(2).step_by(3).sum::<f32>() > -8.4;
        still = if s.dq.iter().all(|v| v.abs() < 0.15) { still + 1 } else { 0 };
        up = open && (up || still > 100);
        track.push((o.position, rpy, up));
    }
    let mut packets = vec![];
    let mut i = 0;
    while i + 14 < cloud.len() {
        let t = f64::from_le_bytes(cloud[i..i + 8].try_into().unwrap());
        let n = u16::from_le_bytes([cloud[i + 10], cloud[i + 11]]) as usize;
        packets.push((t, [cloud[i + 8], cloud[i + 12], cloud[i + 13]], &cloud[i + 14..i + 14 + n]));
        i += 14 + n;
    }
    let goal = std::env::var("GOAL").ok().map(|g| { let v: Vec<f32> = g.split(',').map(|v| v.parse().unwrap()).collect(); [v[0], v[1]] });
    let first = packets[0].0;
    let (mut map, mut planner) = (GroundMap::new(240, 0.05), Planner::new(0.08));
    let (mut k, mut drift, mut stood) = (0, 0f32, false);
    for step in 0.. {
        let now = step as f64 * 0.1;
        let at = |t: f64| track.get(((t - shift) * 500.).max(0.) as usize).copied();
        let (Some(p), Some(taken)) = (at(now), at(now - 0.1)) else { break };
        let mut pictures: Vec<([u8; 3], Vec<[f32; 3]>)> = vec![];
        while k < packets.len() && packets[k].0 - first < now {
            let j = pictures.iter().position(|q| q.0 == packets[k].1).unwrap_or_else(|| { pictures.push((packets[k].1, vec![])); pictures.len() - 1 });
            points::decode(packets[k].2, &mut pictures[j].1);
            k += 1;
        }
        if p.2 != stood { (stood, drift) = (p.2, 0.); map.clear(); planner = Planner::new(0.08); }
        if !stood { continue; }
        map.recenter(p.0[0], p.0[1]);
        let pose = |drift: f32| Pose::from_xyz_rpy([taken.0[0], taken.0[1], taken.0[2] - drift], taken.1[0], taken.1[1], taken.1[2]);
        if let Some(e) = pictures.iter().max_by_key(|p| p.1.len()).and_then(|p| map.height_error(&p.1, &pose(drift), 40)) { drift += e; }
        for q in pictures.iter().filter(|q| !q.1.is_empty()) { map.insert(&q.1, &pose(drift)); }
        let (here, yaw) = ([p.0[0], p.0[1]], p.1[2]);
        let walls = planner.survey(&View { side: 240, cell: 0.05, ground: &|x, y| map.at(x, y) }, here, yaw);
        let steer = goal.map_or(String::new(), |g| match planner.plan(&View { side: 240, cell: 0.05, ground: &|x, y| map.at(x, y) }, here, g, 0.1) {
            Way::To(t) => format!(" at {:.2} {:.2} yaw {:.0} steers to {:.2} {:.2}, {:.0}", here[0], here[1], yaw.to_degrees(), t[0], t[1], go1_nav::wrap((t[1] - here[1]).atan2(t[0] - here[0]) - yaw).to_degrees()),
            _ => " no way".into(),
        });
        let (s, c) = yaw.sin_cos();
        let way = free(&walls, here, yaw, [0.2, 0.]);
        let sees = seen(&|x, y| map.at(x, y).is_some(), here, yaw);
        let local = |w: &[f32; 2]| { let (x, y) = (w[0] - here[0], w[1] - here[1]); [c * x + s * y, c * y - s * x] };
        let near = walls.iter().map(local).filter(|w| w[0] > 0. && w[1].abs() < 0.25).min_by(|a, b| a[0].total_cmp(&b[0]));
        // GRID=8.5: the map ahead at that time, cm over the lowest cell under the robot; * is a wall.
        if std::env::var("GRID").is_ok_and(|g| g.split(',').any(|g| g.parse::<f64>().is_ok_and(|g| (g - now).abs() < 0.05))) {
            let base = p.0[2];
            for i in (-4..26).rev() {
                let row: Vec<String> = (-10..=10).rev().map(|j| {
                    let (dx, dy) = (i as f32 * 0.05, j as f32 * 0.05);
                    let q = [here[0] + c * dx - s * dy, here[1] + s * dx + c * dy];
                    let wall = walls.iter().any(|w| (w[0] - q[0]).abs() < 0.026 && (w[1] - q[1]).abs() < 0.026);
                    map.at(q[0], q[1]).map_or(if wall { "  *".into() } else { "  .".into() }, |h| format!("{:>3.0}{}", (h.0 - base) * 100., if wall { "*" } else { " " }))
                }).map(|t| format!("{t:<4}")).collect();
                println!("{:>5.2} {}", i as f32 * 0.05, row.join(""));
            }
        }
        println!("{now:.1} walked {:.2} free {way:.2} seen {sees:.2} speed {:.2} nearest {}{steer}", p.0[0], safe_speed(way.min(sees)).min(0.2), near.map_or("-".into(), |w| format!("{:.2} {:.2}", w[0], w[1])));
    }
}
