//! go1-cam: the robot's cameras as JPEG over HTTP.
//!
//! Unitree's camera nodes hold the camera devices, but they also copy each frame into System V
//! shared memory: key 9000 + camera number, a 4-byte status word, then 464 x 400 BGR of one eye.
//! We attach read-only. Unitree's obstacle detection keeps running. A frame is copied and
//! encoded only when a client asks, so an idle service costs no CPU.
//!
//!   GET /                 cameras on this computer
//!   GET /<name>.jpg       newest frame; 503 if the camera has stopped
//!
//! Environment: GO1_CAM_LISTEN (0.0.0.0:8780), GO1_CAM_QUALITY (80).

use jpeg_encoder::{ColorType, Encoder};
use std::time::{Duration, Instant};

const CAMERAS: [(&str, i32); 5] = [("face", 1), ("chin", 2), ("left", 3), ("right", 4), ("belly", 5)];
const W: usize = 464;
const H: usize = 400;
const HEADER: usize = 4;
const FRAME: usize = W * H * 3;

struct Shm {
    p: *const u8,
}

impl Shm {
    /// Attach read-only. A restarted Unitree node can make a new segment, so we attach per request.
    fn attach(key: i32) -> Option<Shm> {
        unsafe {
            let id = libc::shmget(key as libc::key_t, HEADER + FRAME, 0);
            if id < 0 {
                return None;
            }
            let p = libc::shmat(id, std::ptr::null(), libc::SHM_RDONLY);
            (p as isize != -1).then_some(Shm { p: p as *const u8 })
        }
    }
    fn copy(&self, out: &mut [u8]) {
        // Another process writes this memory, so copy through the raw pointer; never make a reference to it.
        unsafe { std::ptr::copy_nonoverlapping(self.p.add(HEADER), out.as_mut_ptr(), out.len().min(FRAME)) }
    }
}
impl Drop for Shm {
    fn drop(&mut self) {
        unsafe { libc::shmdt(self.p as *const _) };
    }
}

#[derive(Debug, PartialEq)]
enum Grab {
    Frame(Vec<u8>),
    Stopped,
}

/// Get a whole, live frame. `read` copies the shared frame. Wait until the content changes (the
/// camera is alive), then until two copies in a row are equal (the writer is not in the middle of it).
fn grab(mut read: impl FnMut(&mut [u8]), len: usize, limit: Duration, pause: Duration) -> Grab {
    let t0 = Instant::now();
    let (mut a, mut b) = (vec![0u8; len], vec![0u8; len]);
    read(&mut a);
    let mut changed = false;
    while t0.elapsed() < limit {
        std::thread::sleep(pause);
        read(&mut b);
        let same = a == b;
        if changed && same {
            return Grab::Frame(b);
        }
        changed |= !same;
        std::mem::swap(&mut a, &mut b);
    }
    Grab::Stopped
}

fn main() {
    let env = |k: &str, d: &str| std::env::var(k).unwrap_or_else(|_| d.to_string());
    let listen = env("GO1_CAM_LISTEN", "0.0.0.0:8780");
    let quality: u8 = env("GO1_CAM_QUALITY", "80").parse().expect("GO1_CAM_QUALITY");
    let server = tiny_http::Server::http(&listen).expect("listen");
    let header = |k: &str, v: &str| tiny_http::Header::from_bytes(k, v).unwrap();
    eprintln!("go1-cam on {listen}");
    for req in server.incoming_requests() {
        let path = req.url().split('?').next().unwrap_or("").to_string();
        let text = |code: u16, s: String| tiny_http::Response::from_string(s).with_status_code(code).boxed();
        let resp = if path == "/" {
            let here: Vec<String> = CAMERAS.iter().filter(|c| Shm::attach(9000 + c.1).is_some()).map(|c| format!("\"{}\"", c.0)).collect();
            text(200, format!("{{\"cameras\":[{}]}}\n", here.join(",")))
        } else if let Some(cam) = path.strip_prefix('/').and_then(|p| p.strip_suffix(".jpg")).and_then(|n| CAMERAS.iter().find(|c| c.0 == n)) {
            match Shm::attach(9000 + cam.1) {
                None => text(404, format!("camera {} is not on this computer\n", cam.0)),
                Some(shm) => match grab(|b| shm.copy(b), FRAME, Duration::from_millis(500), Duration::from_millis(4)) {
                    Grab::Stopped => text(503, format!("camera {} gives no new frames\n", cam.0)),
                    Grab::Frame(bgr) => {
                        let mut jpg = Vec::with_capacity(64 * 1024);
                        match Encoder::new(&mut jpg, quality).encode(&bgr, W as u16, H as u16, ColorType::Bgr) {
                            Ok(()) => tiny_http::Response::from_data(jpg).with_header(header("Content-Type", "image/jpeg")).with_header(header("Cache-Control", "no-store")).boxed(),
                            Err(e) => text(500, format!("{e}\n")),
                        }
                    }
                },
            }
        } else {
            text(404, "not found\n".into())
        };
        let _ = req.respond(resp);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const L: Duration = Duration::from_millis(100);
    const P: Duration = Duration::from_micros(100);

    #[test]
    fn frozen_camera_is_reported() {
        assert_eq!(grab(|b| b.fill(7), 16, L, P), Grab::Stopped);
    }
    #[test]
    fn half_written_frame_is_not_returned() {
        // old frame, half of the new one, then the new one stays
        let mut n = 0;
        let got = grab(|b| { n += 1; match n { 1 | 2 => b.fill(1), 3 => { b.fill(1); b[..8].fill(2) } _ => b.fill(2) } }, 16, L, P);
        assert_eq!(got, Grab::Frame(vec![2; 16]));
    }
}
