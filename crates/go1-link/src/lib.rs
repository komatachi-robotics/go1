//! Operator link for places where radio is bad or jammed.
//!
//! No radio is immune to jamming. This link makes the robot need very little of it: an order is one packet of
//! at most 64 bytes, it goes out on every path at once (Wi-Fi, a serial long-range radio, a fibre or cable),
//! and it is repeated until the robot confirms it. One packet through one path is enough. Orders are missions
//! that the robot finishes alone.
//!
//! Packet: sender (1), number (8), encrypted message, tag (16). ChaCha20-Poly1305 with a shared 32-byte key.
//! The sender and the number are the nonce, so a number is never used twice: it starts at the clock time in
//! microseconds and only grows. The receiver takes each number once, which also removes copies from other paths.

use chacha20poly1305::{aead::{Aead, KeyInit, Payload}, ChaCha20Poly1305, Nonce};
use std::time::{SystemTime, UNIX_EPOCH};

pub const OPERATOR: u8 = 1;
pub const ROBOT: u8 = 2;
const HEAD: usize = 9;
/// Longest packet on the air.
pub const MAX: usize = 64;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Message {
    /// The operator is there. Also answers `Status` packets.
    Hello,
    Stop,
    Stand,
    LieDown,
    /// Metres in the frame of the start pose, m/s, and what to do when the operator is silent.
    Goto { x: f32, y: f32, speed: f32, silence: Silence },
    Return,
    /// From the robot. `done` is the number of the newest order it took.
    Status { done: u64, phase: u8, mission: u8, battery: u8, fault: u8, x: f32, y: f32 },
}

/// What the robot does when it hears nothing for `seconds`. 0 seconds: finish the mission.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Silence { pub seconds: u16 }

impl Message {
    fn encode(&self) -> Vec<u8> {
        let mut b = Vec::with_capacity(24);
        match *self {
            Message::Hello => b.push(0),
            Message::Stop => b.push(1),
            Message::Stand => b.push(2),
            Message::LieDown => b.push(3),
            Message::Goto { x, y, speed, silence } => {
                b.push(4);
                for v in [x, y, speed] { b.extend(v.to_le_bytes()); }
                b.extend(silence.seconds.to_le_bytes());
            }
            Message::Return => b.push(5),
            Message::Status { done, phase, mission, battery, fault, x, y } => {
                b.push(6);
                b.extend(done.to_le_bytes());
                b.extend([phase, mission, battery, fault]);
                for v in [x, y] { b.extend(v.to_le_bytes()); }
            }
        }
        b
    }

    fn decode(b: &[u8]) -> Option<Message> {
        let f = |o: usize| Some(f32::from_le_bytes(b.get(o..o + 4)?.try_into().ok()?)).filter(|v| v.is_finite());
        let (m, len) = match b.first()? {
            0 => (Message::Hello, 1),
            1 => (Message::Stop, 1),
            2 => (Message::Stand, 1),
            3 => (Message::LieDown, 1),
            4 => (Message::Goto { x: f(1)?, y: f(5)?, speed: f(9)?, silence: Silence { seconds: u16::from_le_bytes(b.get(13..15)?.try_into().ok()?) } }, 15),
            5 => (Message::Return, 1),
            6 => (Message::Status { done: u64::from_le_bytes(b.get(1..9)?.try_into().ok()?), phase: *b.get(9)?, mission: *b.get(10)?, battery: *b.get(11)?, fault: *b.get(12)?, x: f(13)?, y: f(17)? }, 21),
            _ => return None,
        };
        (b.len() == len).then_some(m)
    }

    /// Orders change what the robot does. They are repeated until confirmed.
    pub fn is_order(&self) -> bool { !matches!(self, Message::Hello | Message::Status { .. }) }
}

fn nonce(sender: u8, number: u64) -> Nonce {
    let mut n = [0u8; 12];
    n[0] = sender;
    n[4..].copy_from_slice(&number.to_be_bytes());
    n.into()
}

pub struct Link { cipher: ChaCha20Poly1305, me: u8, number: u64, heard: u64 }

impl Link {
    pub fn new(key: &[u8; 32], me: u8) -> Link { Link::starting_at(key, me, 0) }

    /// `last`: the newest number this side ever sent, if it was saved. Protects a computer whose clock went back.
    pub fn starting_at(key: &[u8; 32], me: u8, last: u64) -> Link {
        let clock = SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |d| d.as_micros() as u64);
        Link { cipher: ChaCha20Poly1305::new(key.into()), me, number: clock.max(last), heard: 0 }
    }

    /// Seal a message. Send the same bytes on every path, as often as needed. Returns its number too.
    pub fn seal(&mut self, m: &Message) -> (u64, Vec<u8>) {
        self.number += 1;
        let mut out = vec![self.me];
        out.extend(self.number.to_be_bytes());
        let body = self.cipher.encrypt(&nonce(self.me, self.number), Payload { msg: &m.encode(), aad: &out }).expect("short message");
        out.extend(body);
        debug_assert!(out.len() <= MAX);
        (self.number, out)
    }

    /// Open a packet of the other side. None: damaged, foreign, old, or already taken from another path.
    pub fn open(&mut self, b: &[u8]) -> Option<(u64, Message)> {
        if b.len() <= HEAD || b.len() > MAX || b[0] == self.me { return None; }
        let number = u64::from_be_bytes(b[1..HEAD].try_into().ok()?);
        if number <= self.heard { return None; }
        let body = self.cipher.decrypt(&nonce(b[0], number), Payload { msg: &b[HEAD..], aad: &b[..HEAD] }).ok()?;
        let m = Message::decode(&body)?;
        self.heard = number;
        Some((number, m))
    }

    /// The newest number taken. Save it and give it to `forget_before`, so old packets stay invalid after a restart.
    pub fn heard(&self) -> u64 { self.heard }
    pub fn forget_before(&mut self, number: u64) { self.heard = self.heard.max(number); }
}

/// Frames on a serial radio: 0x7E, length, packet, so a reader finds the next packet after noise.
/// A wrong start costs nothing: the tag of the packet inside does not fit.
pub mod serial {
    use super::MAX;
    pub fn frame(packet: &[u8]) -> Vec<u8> {
        let mut b = vec![0x7E, packet.len() as u8];
        b.extend(packet);
        b
    }

    #[derive(Default)]
    pub struct Reader { buf: Vec<u8> }
    impl Reader {
        /// Add received bytes and give every candidate packet to `f`. It returns true when the packet was good.
        pub fn push(&mut self, bytes: &[u8], mut f: impl FnMut(&[u8]) -> bool) {
            self.buf.extend(bytes);
            let mut at = 0;
            while at < self.buf.len() {
                if self.buf[at] != 0x7E { at += 1; continue; }
                let Some(&n) = self.buf.get(at + 1) else { break };
                let n = n as usize;
                if n == 0 || n > MAX { at += 1; continue; }
                let Some(p) = self.buf.get(at + 2..at + 2 + n) else { break };
                at += if f(p) { 2 + n } else { 1 };
            }
            self.buf.drain(..at);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const KEY: [u8; 32] = [7; 32];
    const GO: Message = Message::Goto { x: 120.5, y: -3.0, speed: 0.5, silence: Silence { seconds: 600 } };

    fn pair() -> (Link, Link) { (Link::new(&KEY, OPERATOR), Link::new(&KEY, ROBOT)) }

    #[test]
    fn every_message_arrives_once_and_is_small() {
        let (mut a, mut b) = pair();
        let status = Message::Status { done: 9, phase: 3, mission: 1, battery: 57, fault: 0, x: 1.0, y: -2.0 };
        for m in [Message::Hello, Message::Stop, Message::Stand, Message::LieDown, GO, Message::Return, status] {
            let (n, p) = a.seal(&m);
            assert!(p.len() <= MAX, "{}", p.len());
            assert_eq!(b.open(&p), Some((n, m)));
            assert_eq!(b.open(&p), None, "a copy from another path, or a replay");
        }
    }

    #[test]
    fn changed_foreign_old_and_own_packets_are_refused() {
        let (mut a, mut b) = pair();
        let (_, old) = a.seal(&Message::Return);
        let (_, p) = a.seal(&GO);
        for i in 0..p.len() {
            for bit in 0..8 {
                let mut bad = p.clone();
                bad[i] ^= 1 << bit;
                assert_eq!(b.open(&bad), None, "{i} {bit}");
            }
        }
        for n in 0..p.len() { assert_eq!(b.open(&p[..n]), None); }
        assert!(b.open(&p).is_some());
        assert_eq!(b.open(&old), None);
        assert_eq!(a.open(&p), None, "own packet sent back");
        let (_, other) = Link::new(&[8; 32], OPERATOR).seal(&Message::Stop);
        assert_eq!(b.open(&other), None);
    }

    #[test]
    fn numbers_survive_a_clock_that_went_back() {
        let (mut a, mut b) = pair();
        let (n, p) = a.seal(&Message::Stop);
        b.open(&p).unwrap();
        let far = n + 10_000_000_000;
        assert!(Link::starting_at(&KEY, OPERATOR, far).seal(&Message::Stop).0 > far);
        let mut again = Link::new(&KEY, ROBOT);
        again.forget_before(b.heard());
        assert_eq!(again.open(&p), None, "replay after a restart");
    }

    /// 60 % of the bytes on the serial radio are noise. The packet still arrives.
    #[test]
    fn serial_reader_finds_packets_in_noise() {
        let (mut a, mut b) = pair();
        let mut r = serial::Reader::default();
        let (mut seed, mut got) = (1u32, 0);
        for _ in 0..200 {
            let mut stream: Vec<u8> = (0..60).map(|_| { seed = seed.wrapping_mul(1664525).wrapping_add(1013904223); (seed >> 24) as u8 }).collect();
            stream.extend(serial::frame(&a.seal(&GO).1));
            for part in stream.chunks(7) { r.push(part, |p| b.open(p).is_some_and(|(_, m)| { got += (m == GO) as u32; true })); }
        }
        // A false start near the end waits for the next bytes, so the last one may be missing.
        assert!(got >= 199, "{got}");
    }
}
