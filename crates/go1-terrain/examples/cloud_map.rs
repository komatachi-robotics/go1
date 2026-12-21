//! Diagnostic only. LE u32 count + packed LE XYZ f32 points in trunk metres.
//! Emit 80x80 bytes per frame, with zero for unknown and 128 at trunk height.
//! Each frame stands alone. No cross-camera or temporal fusion without odometry.
use go1_terrain::{HeightMap, Pose};
use std::io::{self, BufRead, Read, Write};

fn main() -> io::Result<()> {
    let pose = Pose::from_xyz_rpy([0.; 3], 0., 0., 0.);
    let mut input = io::stdin().lock();
    let mut output = io::stdout().lock();
    let mut raw = Vec::new();
    let mut points = Vec::new();
    let mut grid = Vec::new();
    let mut map = HeightMap::new(3.2, 0.04);
    while !input.fill_buf()?.is_empty() {
        let mut count = [0; 4];
        input.read_exact(&mut count)?;
        let n = u32::from_le_bytes(count) as usize;
        if !(1..=65536).contains(&n) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "bad point count",
            ));
        }
        raw.resize(n * 12, 0);
        input.read_exact(&mut raw)?;
        points.clear();
        for p in raw.chunks_exact(12) {
            let xyz: [f32; 3] = std::array::from_fn(|i| {
                f32::from_le_bytes(p[i * 4..i * 4 + 4].try_into().unwrap())
            });
            if xyz.iter().all(|v| v.is_finite() && v.abs() < 1.6) && xyz[2] >= -1.27 {
                points.push(xyz);
            }
        }
        map.clear();
        map.insert(&points, &pose);
        map.encode_u8(0., &mut grid);
        output.write_all(&grid)?;
        output.flush()?;
    }
    Ok(())
}
