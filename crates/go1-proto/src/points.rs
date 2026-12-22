//! Ground points from a camera, for the height map. One packet holds up to 230 points and stands alone.
//!
//! Magic (4), number (4), then x, y, z of each point in mm (i16), in the trunk frame: x forward, y left, z up.

const MAGIC: [u8; 4] = *b"G1PT";
pub const MAX_POINTS: usize = 230;
pub const MAX_LEN: usize = 8 + 6 * MAX_POINTS;

pub fn encode(number: u32, points: &[[f32; 3]]) -> Vec<u8> {
    assert!(points.len() <= MAX_POINTS);
    let mut b = Vec::with_capacity(8 + 6 * points.len());
    b.extend(MAGIC);
    b.extend(number.to_le_bytes());
    for v in points.iter().flatten() { b.extend(((v * 1000.).round() as i16).to_le_bytes()); }
    b
}

/// Appends the points to `out`. None: not such a packet, and `out` is as before.
pub fn decode(b: &[u8], out: &mut Vec<[f32; 3]>) -> Option<u32> {
    if b.len() < 14 || b.len() > MAX_LEN || b[..4] != MAGIC || (b.len() - 8) % 6 != 0 { return None; }
    out.extend(b[8..].chunks_exact(6).map(|p| std::array::from_fn(|i| i16::from_le_bytes([p[2 * i], p[2 * i + 1]]) as f32 * 1e-3)));
    Some(u32::from_le_bytes(b[4..8].try_into().unwrap()))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn points_survive_and_bad_packets_do_not() {
        let p = [[1.234f32, -0.5, -0.301], [0., 2.5, 0.1]];
        let (b, mut out) = (encode(7, &p), vec![]);
        assert_eq!(decode(&b, &mut out), Some(7));
        for (a, b) in p.iter().flatten().zip(out.iter().flatten()) { assert!((a - b).abs() < 1e-3); }
        for bad in [&b[..b.len() - 1], &b[..8], &[0; 14][..]] { assert_eq!(decode(bad, &mut out), None); }
        assert_eq!(out.len(), 2);
    }
}
