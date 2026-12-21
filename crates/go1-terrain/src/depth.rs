//! Rectified pinhole camera. Depth is axial distance in metres, not ray length.
pub struct Camera {
    pub width: usize,
    pub height: usize,
    pub fx: f32,
    pub fy: f32,
    pub cx: f32,
    pub cy: f32,
}

impl Camera {
    /// Pixel centres have integer coordinates. Output axes are forward, left, up.
    pub fn project(&self, depth: &[f32], points: &mut Vec<[f32; 3]>) -> Result<(), &'static str> {
        points.clear();
        if self.width.checked_mul(self.height) != Some(depth.len())
            || depth.is_empty()
            || ![self.fx, self.fy, self.cx, self.cy]
                .iter()
                .all(|v| v.is_finite())
            || self.fx <= 0.0
            || self.fy <= 0.0
        {
            return Err("invalid camera or frame dimensions");
        }
        for (v, row) in depth.chunks_exact(self.width).enumerate() {
            for (u, &x) in row.iter().enumerate() {
                if x.is_finite() && x > 0.0 {
                    points.push([
                        x,
                        x * (self.cx - u as f32) / self.fx,
                        x * (self.cy - v as f32) / self.fy,
                    ]);
                }
            }
        }
        Ok(())
    }
}

#[test]
fn projection() {
    let mut cam = Camera {
        width: 3,
        height: 2,
        fx: 4.,
        fy: 2.,
        cx: 1.,
        cy: 0.,
    };
    let mut p = vec![];
    cam.project(&[0., f32::INFINITY, -1., 2., f32::NAN, 4.], &mut p)
        .unwrap();
    assert_eq!(p, [[2., 0.5, -1.], [4., -1., -2.]]);
    assert!(cam.project(&[1.], &mut p).is_err());
    assert!(p.is_empty());
    cam.fx = 0.;
    assert!(cam.project(&[1.; 6], &mut p).is_err());
}
