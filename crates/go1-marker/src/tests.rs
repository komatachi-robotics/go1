use super::*;
use std::sync::OnceLock;

/// A calibration file of a made-up fisheye lens, level, looking ahead.
fn file() -> Vec<u8> {
    let mut b = b"EYE1\x01\0\0\0".to_vec();
    for v in [5.5f32, 220., 110., 0., 0., 1., -1., 0., 0., 0., -1., 0., 0.28, 0.01, 0.05] { b.extend(v.to_le_bytes()); }
    b.extend([0; 16]);
    for side in [0, 928] {
        for j in 0..200 { for i in 0..464 {
            let (x, y) = ((i as f32 - 231.5) / 220., (j as f32 - 99.5) / 110.);
            let n = 1. + (x * x + y * y + 1.).sqrt();
            let (u, v) = ((480. * x / n + 455.) * 32., (480. * y / n + 360.) * 32.);
            let (u, v) = (u.round() as u32 + side * 32, v.round() as u32);
            b.extend((((v >> 5) * 1856 + (u >> 5)) << 10 | (v & 31) << 5 | u & 31).to_le_bytes());
        } }
    }
    b
}

/// The lens, and the direction of each pixel.
fn eye() -> &'static (Lens, Vec<Option<Vec3>>) {
    static EYE: OnceLock<(Lens, Vec<Option<Vec3>>)> = OnceLock::new();
    EYE.get_or_init(|| {
        let l = Lens::read(&file()).unwrap();
        let rays = (0..lens::W * lens::H).map(|i| l.ray([(i % lens::W) as f32, (i / lens::W) as f32])).collect();
        (l, rays)
    })
}

struct Scene { id: u8, place: Place, roll: f32, pitch: f32, blur: f32, noise: f32, white: f32, black: f32 }
impl Default for Scene {
    fn default() -> Scene { Scene { id: 7, place: Place { at: [1.8, 0.2, 0.05], heading: 0.2 }, roll: 0., pitch: 0., blur: 0.7, noise: 3., white: 190., black: 40. } }
}

impl Scene {
    fn draw(&self) -> Picture {
        let (l, rays) = eye();
        let (w, h) = (lens::W, lens::H);
        let ((sr, cr), (sp, cp), (s, c)) = (self.roll.sin_cos(), self.pitch.sin_cos(), self.place.heading.sin_cos());
        let level = |v: Vec3| { let (y, z) = (cr * v[1] - sr * v[2], sr * v[1] + cr * v[2]); [cp * v[0] + sp * z, y, cp * z - sp * v[0]] };
        let e = level(l.at);
        let m = std::array::from_fn::<f32, 3, _>(|i| self.place.at[i] - e[i]);
        let mut grey: Vec<f32> = (0..w * h).map(|i| {
            let (x, y) = (i % w, i / w);
            let floor = 95. + 25. * ((x / 23 + y / 17) % 3) as f32; // something in the background
            let Some(a) = rays[i] else { return 10. };
            let step = |j: usize| rays.get(j).copied().flatten().unwrap_or(a);
            let (r, d) = (step(i + 1), step(i + w));
            let mut sum = 0.;
            for k in 0..16 {
                let (p, q) = ((k % 4) as f32 / 4. - 0.375, (k / 4) as f32 / 4. - 0.375);
                let v = level(std::array::from_fn(|i| a[i] + p * (r[i] - a[i]) + q * (d[i] - a[i])));
                let far = (m[0] * c + m[1] * s) / (v[0] * c + v[1] * s);
                let left = (far * v[1] - m[1]) * c - (far * v[0] - m[0]) * s;
                let up = far * v[2] - m[2];
                let (i, j) = ((0.5 - left / SIZE) * 6., (0.5 - up / SIZE) * 6.);
                sum += if far < 0. || !(-1.0..7.0).contains(&i) || !(-1.0..7.0).contains(&j) { floor }
                    else if !(0.0..6.0).contains(&i) || !(0.0..6.0).contains(&j) || find::white(self.id, i as usize, j as usize) { self.white } else { self.black };
            }
            sum / 16.
        }).collect();
        if self.blur > 0. {
            let k: Vec<f32> = (-4..=4).map(|i| (-(i * i) as f32 / (2. * self.blur * self.blur)).exp()).collect();
            let all: f32 = k.iter().sum();
            for step in [1, w] { grey = (0..w * h).map(|i| (0..9).map(|j| k[j] * grey[(i + j * step).saturating_sub(4 * step).min(w * h - 1)]).sum::<f32>() / all).collect(); }
        }
        let mut r = Dice(1);
        Picture { width: w, height: h, grey: grey.iter().map(|g| (g + self.noise * r.normal()).round().clamp(0., 255.) as u8).collect() }
    }
    fn look(&self) -> Vec<(u8, Option<Place>)> {
        let l = &eye().0;
        find(&self.draw()).iter().map(|f| {
            let rays = f.corners.map(|c| l.ray(c).unwrap());
            (f.id, locate(&rays, l.at, self.roll, self.pitch, SIZE))
        }).collect()
    }
    /// Error of the place, m, and of the heading, degrees.
    fn error(&self) -> (f32, f32) {
        let seen = self.look();
        let [(id, Some(p))] = seen[..] else { panic!("{:?} gives {seen:?}", self.place) };
        assert_eq!(id, self.id);
        let d: Vec3 = std::array::from_fn(|i| p.at[i] - self.place.at[i]);
        (dot(&d, &d).sqrt(), (p.heading - self.place.heading).to_degrees().abs())
    }
}

struct Dice(u64);
impl Dice {
    fn next(&mut self) -> u64 { self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407); self.0 >> 33 }
    fn normal(&mut self) -> f32 { (0..12).map(|_| self.next() as f32 / (1u64 << 31) as f32).sum::<f32>() - 6. }
}

fn at(x: f32, y: f32, heading: f32) -> Place { Place { at: [x, y, 0.05], heading } }

#[test]
fn a_pixel_has_one_direction() {
    let l = &eye().0;
    for v in [[1., 0., 0.], [1., 0.9, 0.3], [1., -0.9, -0.5], [2., 0.1, 0.7]] {
        let r = l.ray(l.pixel(v).unwrap()).unwrap();
        for i in 0..3 { assert!((r[i] / r[0] - v[i] / v[0]).abs() < 2e-3, "{v:?} {r:?}"); }
    }
    assert!(l.ray([5., 5.]).is_none());
    assert!(Lens::read(&file()[1..]).is_none());
}

#[test]
fn place_and_heading() {
    for (place, far, turned) in [(at(1., 0., 0.), 0.01, 1.5), (at(1.3, 0.2, 0.2), 0.02, 3.), (at(1.8, -0.4, -0.4), 0.03, 4.), (at(2.6, 0.3, 0.5), 0.06, 6.)] {
        let e = Scene { place, ..Default::default() }.error();
        assert!(e.0 < far && e.1 < turned, "{place:?}: {e:?}");
    }
}

#[test]
fn blur_noise_and_poor_light() {
    for s in [Scene { blur: 1.3, ..Default::default() }, Scene { noise: 12., ..Default::default() }, Scene { white: 100., black: 45., ..Default::default() }] {
        let e = Scene { place: at(1.6, 0.1, 0.3), ..s }.error();
        assert!(e.0 < 0.05 && e.1 < 6., "{e:?}");
    }
}

#[test]
fn a_tilted_robot() {
    for (roll, pitch) in [(0.15, 0.), (-0.15, 0.1), (0., -0.15)] {
        let e = Scene { roll, pitch, place: at(1.4, 0.1, -0.2), ..Default::default() }.error();
        assert!(e.0 < 0.03 && e.1 < 4., "{roll} {pitch}: {e:?}");
    }
    // The picture is tilted and the IMU does not know: not an upright marker.
    let (l, s) = (&eye().0, Scene { roll: 0.2, place: at(1.4, 0.1, 0.), ..Default::default() });
    let f = find(&s.draw())[0];
    assert_eq!(locate(&f.corners.map(|c| l.ray(c).unwrap()), l.at, 0., 0., SIZE), None);
}

#[test]
fn each_number_is_told_apart() {
    for id in (0..50).step_by(7) { assert_eq!(Scene { id, place: at(1.4, 0., 0.1), ..Default::default() }.look()[0].0, id); }
}

#[test]
fn no_marker_where_none_is() {
    // Too far, almost no contrast, and noise.
    assert_eq!(Scene { place: at(6., 0., 0.), ..Default::default() }.look(), []);
    assert_eq!(Scene { white: 100., black: 88., ..Default::default() }.look(), []);
    let mut r = Dice(3);
    for size in [1, 6, 16] {
        let tiles: Vec<u8> = (0..lens::W * lens::H).map(|_| if r.next() % 2 == 0 { 30 } else { 200 }).collect();
        let grey = (0..lens::W * lens::H).map(|i| tiles[i / lens::W / size * lens::W + i % lens::W / size]).collect();
        assert_eq!(find(&Picture { width: lens::W, height: lens::H, grey }), []);
    }
}

#[test]
fn damaged_pictures_are_refused() {
    assert!(Picture::from_jpeg(b"").is_none());
    assert!(Picture::from_jpeg(&[0xff, 0xd8, 0xff, 0xd9]).is_none());
}

/// cargo test --release -p go1-marker -- --ignored --nocapture
#[test]
#[ignore]
fn table_of_errors() {
    for x in [1., 1.25, 1.5, 2., 2.5, 3., 3.5] { for turned in [0., 0.15, 0.4, 0.8] {
        let (mut far, mut turn, mut seen, mut n) = (0f32, 0f32, 0, 0);
        for i in 0..20 {
            let s = Scene { place: at(x + 0.01 * i as f32, 0.02 * i as f32, turned), blur: 0.8, noise: 4., ..Default::default() };
            n += 1;
            if let [(_, Some(p))] = s.look()[..] {
                seen += 1;
                far = far.max((p.at[0] - s.place.at[0]).hypot(p.at[1] - s.place.at[1]));
                turn = turn.max((p.heading - turned).to_degrees().abs());
            }
        }
        println!("{x} m, turned {turned}: {seen} of {n}, worst {:.1} cm, {turn:.1} degrees", far * 100.);
    } }
}
