//! Markers in a saved picture of go1-cam:  cargo run --release -p go1-marker --example find -- camera1.map face.jpg [roll pitch]
//! roll, pitch: of the trunk when the picture was taken, rad. Prints metres and degrees in the level trunk frame.

use go1_marker::{find, locate, Lens, Picture, SIZE};

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let read = |i: usize| std::fs::read(a.get(i).expect("usage: find camera1.map face.jpg [roll pitch]")).expect("file");
    let angle = |i: usize| a.get(i).map_or(0., |v| v.parse::<f32>().expect("rad"));
    let lens = Lens::read(&read(1)).expect("not a calibration file of make_maps.py");
    let jpeg = read(2);
    let t = std::time::Instant::now();
    let picture = Picture::from_jpeg(&jpeg).expect("not a 464 x 400 JPEG");
    let found = find(&picture);
    eprintln!("{} markers, {:.1} ms", found.len(), t.elapsed().as_secs_f32() * 1e3);
    for f in found {
        let rays = f.corners.map(|c| lens.ray(c));
        let place = if let [Some(p), Some(q), Some(r), Some(s)] = rays { locate(&[p, q, r, s], lens.at, angle(3), angle(4), SIZE) } else { None };
        match place {
            Some(p) => println!("{} {:.3} {:.3} {:.3} {:.1}", f.id, p.at[0], p.at[1], p.at[2], p.heading.to_degrees()),
            None => println!("{} place not clear", f.id),
        }
    }
}
