//! The handheld remote. Its 40 bytes arrive inside every `LowState`, so it works without Wi-Fi.
//! Layout of the Unitree SDK (`xRockerBtnDataStruct`): 2 header bytes, 16 button bits, five floats.

use std::time::{Duration, Instant};

/// Button bits, lowest first.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Button {
    R1 = 1 << 0, L1 = 1 << 1, Start = 1 << 2, Select = 1 << 3, R2 = 1 << 4, L2 = 1 << 5, F1 = 1 << 6, F2 = 1 << 7,
    A = 1 << 8, B = 1 << 9, X = 1 << 10, Y = 1 << 11, Up = 1 << 12, Right = 1 << 13, Down = 1 << 14, Left = 1 << 15,
}

/// Sticks are -1..1: right and up are positive.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Remote {
    pub buttons: u16,
    pub lx: f32,
    pub ly: f32,
    pub rx: f32,
    pub ry: f32,
}

/// Stick noise near the centre counts as zero.
pub const DEAD_ZONE: f32 = 0.08;

/// Bytes of the short form inside our own packets.
pub const PACKED: usize = 8;

/// Finds a remote that is out of reach although its last values keep coming: a pushed real stick is never exactly still.
pub struct Watch { last: [u8; 24], since: Instant }
impl Watch {
    const LIMIT: Duration = Duration::from_secs(3);
    pub fn new(now: Instant) -> Watch { Watch { last: [0; 24], since: now } }
    pub fn check(&mut self, b: &[u8; 40], now: Instant) -> Option<Remote> {
        if b[..24] != self.last { (self.since, self.last) = (now, b[..24].try_into().unwrap()); }
        Remote::decode(b).filter(|r| r.drive() == [0.0; 3] || now - self.since < Self::LIMIT)
    }
}

impl Remote {
    /// 1 when present, 0, buttons, then the sticks in 1/127.
    pub fn pack(r: Option<Remote>) -> [u8; PACKED] {
        let Some(r) = r else { return [0; PACKED] };
        let [a, b] = r.buttons.to_le_bytes();
        let s = |v: f32| (v.clamp(-1.0, 1.0) * 127.0).round() as i8 as u8;
        [1, 0, a, b, s(r.lx), s(r.ly), s(r.rx), s(r.ry)]
    }
    pub fn unpack(b: &[u8]) -> Option<Remote> {
        if b.len() != PACKED || b[0] != 1 { return None; }
        let s = |v: u8| (v as i8 as f32 / 127.0).max(-1.0);
        Some(Remote { buttons: u16::from_le_bytes([b[2], b[3]]), lx: s(b[4]), ly: s(b[5]), rx: s(b[6]), ry: s(b[7]) })
    }
    /// None when the bytes cannot come from a remote: all zero (switched off) or a stick out of range.
    pub fn decode(b: &[u8; 40]) -> Option<Remote> {
        if b[..24].iter().all(|x| *x == 0) { return None; }
        let f = |o: usize| f32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
        let (lx, rx, ry, ly) = (f(4), f(8), f(12), f(20));
        if ![lx, rx, ry, ly].iter().all(|v| v.abs() <= 1.05) { return None; } // also rejects NaN
        let z = |v: f32| if v.abs() < DEAD_ZONE { 0.0 } else { ((v.abs() - DEAD_ZONE) / (1.0 - DEAD_ZONE)).min(1.0) * v.signum() };
        Some(Remote { buttons: u16::from_le_bytes([b[2], b[3]]), lx: z(lx), ly: z(ly), rx: z(rx), ry: z(ry) })
    }
    pub fn pressed(&self, b: Button) -> bool { self.buttons & b as u16 != 0 }
    /// L2 + B stops the motors, the combination of the original controller. Select + Start does the same.
    pub fn stop(&self) -> bool {
        (self.pressed(Button::L2) && self.pressed(Button::B)) || (self.pressed(Button::Select) && self.pressed(Button::Start))
    }
    /// Forward, left and turn-left as fractions of the speed limits.
    pub fn drive(&self) -> [f32; 3] { [self.ly, 0.0 - self.lx, 0.0 - self.rx] }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn bytes(buttons: u16, sticks: [f32; 4]) -> [u8; 40] {
        let mut b = [0u8; 40];
        b[..2].copy_from_slice(&[0x55, 0x51]);
        b[2..4].copy_from_slice(&buttons.to_le_bytes());
        for (o, v) in [4, 8, 12, 20].into_iter().zip(sticks) { b[o..o + 4].copy_from_slice(&v.to_le_bytes()); }
        b
    }
    #[test]
    fn sticks_and_buttons() {
        let r = Remote::decode(&bytes(Button::L2 as u16 | Button::B as u16, [-1.0, 0.5, 0.0, 1.0])).unwrap();
        assert!(r.stop() && r.pressed(Button::B) && !r.pressed(Button::A));
        let d = r.drive();
        assert_eq!((d[0], d[1]), (1.0, 1.0));
        assert!((d[2] + 0.4565).abs() < 1e-3);
        assert!(!Remote::decode(&bytes(Button::B as u16, [0.0; 4])).unwrap().stop());
    }
    #[test]
    fn short_form_and_frozen_data() {
        let b = bytes(Button::Y as u16, [-1.0, 0.5, 0.0, 1.0]);
        let r = Remote::decode(&b).unwrap();
        let p = Remote::unpack(&Remote::pack(Some(r))).unwrap();
        assert!(p.buttons == r.buttons && (p.lx, p.ly) == (-1.0, 1.0) && (p.rx - r.rx).abs() < 0.005);
        assert_eq!(Remote::unpack(&Remote::pack(None)), None);
        let (t, s) = (Instant::now(), Duration::from_secs(1));
        let mut w = Watch::new(t);
        assert!(w.check(&b, t).is_some() && w.check(&b, t + 2 * s).is_some());
        assert_eq!(w.check(&b, t + 3 * s), None);
        assert!(w.check(&bytes(0, [-0.99, 0.5, 0.0, 1.0]), t + 4 * s).is_some());
        for k in 5..20 { assert!(w.check(&bytes(0, [0.0; 4]), t + k * s).is_some()); } // in the middle it may be still
    }
    #[test]
    fn centre_noise_and_bad_data() {
        assert_eq!(Remote::decode(&bytes(0, [0.05, -0.07, 0.0, 0.02])).unwrap().drive(), [0.0; 3]);
        assert_eq!(Remote::decode(&[0; 40]), None);
        assert_eq!(Remote::decode(&bytes(0, [f32::NAN, 0.0, 0.0, 0.0])), None);
        assert_eq!(Remote::decode(&bytes(0, [0.0, 3.0, 0.0, 0.0])), None);
    }
}
