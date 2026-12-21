//! Fixed front diagnostic. One 232x200 LE16 depth frame in, one 80x80
//! camera-relative grid out. Any out-of-range return invalidates the frame.
use std::io::{self, BufRead, Read, Write};

const W: usize = 232;
const H: usize = 200;

fn project(raw: &[u8], grid: &mut [u8; 6400]) {
    grid.fill(0);
    for (v, row) in raw.chunks_exact(2 * W).enumerate() {
        for (u, p) in row.chunks_exact(2).enumerate() {
            let mm = u16::from_le_bytes([p[0], p[1]]);
            if mm == 0 {
                continue;
            }
            if !(200..=1000).contains(&mm) {
                grid.fill(0);
                return;
            }
            // Reproduce terrain.packet's rounding before binning at 4 cm.
            let x = (mm as f64 * 0.001) as f32;
            let z = (x as f64 * (99.5 - v as f64) / 110.) as f32;
            if z > 0.3 {
                continue;
            }
            let y = (x as f64 * (115.5 - u as f64) / 110.) as f32;
            let i = (x * 25.).floor() as usize + 40;
            let j = ((y * 25.).floor() as i32 + 40) as usize;
            // All accepted rays are inside the grid. Quantization is
            // monotone, so taking the maximum encoded height is equivalent.
            let cell = &mut grid[i * 80 + j];
            *cell = (*cell).max(((z * 100.).round() + 128.) as u8);
        }
    }
}

fn main() -> io::Result<()> {
    let mut input = io::stdin().lock();
    let mut output = io::stdout().lock();
    let mut raw = vec![0; W * H * 2];
    let mut grid = [0; 6400];
    while !input.fill_buf()?.is_empty() {
        input.read_exact(&mut raw)?;
        project(&raw, &mut grid);
        output.write_all(&grid)?;
        output.flush()?;
    }
    Ok(())
}
