//! Diagnostic only. LE u32 count + packed LE XYZ f32 points in trunk metres.
//! Emit 80x80 bytes per frame, with zero for unknown and 128 at trunk height.
//! Each frame stands alone. No cross-camera or temporal fusion without odometry.
use std::io::{self, BufRead, Read, Write};

// Trunk coordinates already have identity pose. Quantization is monotone,
// so a maximum of encoded heights equals encoding the maximum raw height.
// The moving, multi-frame HeightMap still uses the general fusion path.
fn project(raw: &[u8], grid: &mut [u8; 6400]) {
    grid.fill(0);
    for p in raw.chunks_exact(12) {
        let [x, y, z]: [f32; 3] =
            std::array::from_fn(|i| f32::from_le_bytes(p[i * 4..i * 4 + 4].try_into().unwrap()));
        // Ordered comparisons reject nonfinite values before any cast.
        if !(x.abs() < 1.6 && y.abs() < 1.6 && (-1.27..=0.3).contains(&z)) {
            continue;
        }
        let i = (x * 25.).floor() as i32 + 40;
        let j = (y * 25.).floor() as i32 + 40;
        if (0..80).contains(&i) && (0..80).contains(&j) {
            let cell = &mut grid[(i * 80 + j) as usize];
            *cell = (*cell).max(((z * 100.).round() + 128.) as u8);
        }
    }
}

fn main() -> io::Result<()> {
    let mut input = io::stdin().lock();
    let mut output = io::stdout().lock();
    let mut raw = Vec::new();
    let mut grid = [0; 6400];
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
        project(&raw, &mut grid);
        output.write_all(&grid)?;
        output.flush()?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use go1_terrain::{HeightMap, Pose};

    #[test]
    fn matches_general_projection() {
        let mut reference = HeightMap::new(3.2, 0.04);
        let pose = Pose::from_xyz_rpy([0.; 3], 0., 0., 0.);
        let mut expected = Vec::new();
        let mut grid = [255; 6400];
        let mut seed = 41u32;
        for n in [0, 1, 128, 129, 6400, 65536, 3] {
            let mut points = vec![
                [1.6, 0., 0.],
                [-1.6, 0., 0.],
                [-1.5999999, 1.5999999, -1.27],
                [0., 0., -0.005],
                [0., 0., 0.005],
                [0., 0., 0.3],
                [0., 0., 0.31],
                [f32::NAN, 0., 0.],
                [0., f32::INFINITY, 0.],
                [0., 0., f32::NAN],
            ];
            for _ in 0..n {
                points.push(std::array::from_fn(|_| {
                    seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                    (seed as i32 % 2000) as f32 * 0.001
                }));
            }
            let raw: Vec<u8> = points
                .iter()
                .flatten()
                .flat_map(|x| x.to_le_bytes())
                .collect();
            project(&raw, &mut grid);
            points.retain(|p| p.iter().all(|v| v.abs() < 1.6) && p[2] >= -1.27);
            reference.clear();
            reference.insert(&points, &pose);
            reference.encode_u8(0., &mut expected);
            assert_eq!(grid.as_slice(), expected);
        }
        project(&[], &mut grid);
        assert!(grid.iter().all(|&b| b == 0));
    }
}
