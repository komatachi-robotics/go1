//! Local simulator pipe for tools/train_terrain.py. All fields are little-endian f32.
//! Request: reset, body xyz, yaw, camera translation and rotation, axial depth.
//! Reply: 12 forward rows x 7 lateral samples, then their validity mask.
use go1_terrain::{depth::Camera, HeightMap, Pose};
use std::io::{self, BufRead, Read, Write};

fn main() -> io::Result<()> {
    let cam = Camera {
        width: 48,
        height: 32,
        fx: 24.,
        fy: 24.,
        cx: 23.5,
        cy: 15.5,
    };
    let mut map = HeightMap::new(4., 0.08);
    let mut points = Vec::with_capacity(48 * 32);
    let mut input = io::stdin().lock();
    let mut output = io::stdout().lock();
    let offsets: Vec<_> = (0..12)
        .flat_map(|i| (-3..=3).map(move |j| [0.28 + i as f32 * 0.1, j as f32 * 0.1]))
        .collect();
    let mut frame = [0f32; 17 + 48 * 32];
    let mut bytes = [0u8; 4 * (17 + 48 * 32)];
    while !input.fill_buf()?.is_empty() {
        input.read_exact(&mut bytes)?;
        for (v, b) in frame.iter_mut().zip(bytes.chunks_exact(4)) {
            *v = f32::from_le_bytes(b.try_into().unwrap());
        }
        if frame[0] != 0. {
            map = HeightMap::new(4., 0.08);
        }
        let body = frame[1..4].try_into().unwrap();
        let pose = Pose {
            t: frame[5..8].try_into().unwrap(),
            r: frame[8..17].try_into().unwrap(),
        };
        cam.project(&frame[17..], &mut points).unwrap();
        map.recenter(frame[1], frame[2]);
        map.insert(&points, &pose);
        let mut heights = [0.; 84];
        map.sample(body, frame[4], &offsets, f32::NAN, &mut heights);
        for h in heights {
            output.write_all(&if h.is_finite() { h } else { 0.0 }.to_le_bytes())?;
        }
        for h in heights {
            output.write_all(&(h.is_finite() as u8 as f32).to_le_bytes())?;
        }
        output.flush()?;
    }
    Ok(())
}
