//! Wire format between `go1-core` (the real-time joint loop) and a policy.
//! Fixed-size little-endian datagrams over UDP: no parser, no allocation, one packet each way per tick.

use crate::low::JOINTS;
use crate::remote::{self, Remote};

/// Simulation only. The core separately validates all six cell readings.
pub fn charge_permits_motion(soc: u8, active: bool) -> bool {
    let minimum = if active { 26 } else { 30 };
    (minimum..=100).contains(&soc)
}

/// A low battery stays low until somebody changes it: starting again does not help. An unreadable one (0) may come back.
pub fn battery_empty(soc: u8) -> bool { soc > 0 && !charge_permits_motion(soc, false) && soc <= 100 }

pub const CORE_PORT: u16 = 8010;
pub const TARGET_MAGIC: [u8; 4] = *b"G1LC";
pub const STOP_MAGIC: [u8; 4] = *b"G1ST";
/// Ask go1-core for one try to get up. Accepted only after a tilt stop, when the robot lies still.
pub const RECOVER_MAGIC: [u8; 4] = *b"G1RC";
/// The robot lies folded: switch the motors off without a fault, ready to stand up again.
pub const RELEASE_MAGIC: [u8; 4] = *b"G1RL";
/// Code of go1-core's `Fault::Tilt`.
pub const TILT_FAULT: u8 = 1;
pub const SUBSCRIBE_MAGIC: [u8; 4] = *b"G1SB";
pub const STATE_MAGIC: [u8; 4] = *b"G1LS";
pub const TARGET_LEN: usize = 8 + JOINTS * 20;
/// Without the remote: recordings before 2026-12-24.
pub const OLD_STATE_LEN: usize = 12 + 40 + JOINTS * 12 + 8 + 4;
pub const STATE_LEN: usize = OLD_STATE_LEN + remote::PACKED;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct JointTarget {
    pub q: f32,
    pub dq: f32,
    pub tau: f32,
    pub kp: f32,
    pub kd: f32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Targets {
    pub seq: u32,
    pub joints: [JointTarget; JOINTS],
}

fn put(b: &mut [u8], o: &mut usize, v: f32) {
    b[*o..*o + 4].copy_from_slice(&v.to_le_bytes());
    *o += 4;
}
fn get(b: &[u8], o: &mut usize) -> f32 {
    let v = f32::from_le_bytes([b[*o], b[*o + 1], b[*o + 2], b[*o + 3]]);
    *o += 4;
    v
}

impl Targets {
    pub fn is_finite(&self) -> bool {
        self.joints.iter().all(|j| [j.q, j.dq, j.tau, j.kp, j.kd].iter().all(|v| v.is_finite()))
    }

    pub fn encode(&self) -> [u8; TARGET_LEN] {
        let mut b = [0u8; TARGET_LEN];
        b[..4].copy_from_slice(&TARGET_MAGIC);
        b[4..8].copy_from_slice(&self.seq.to_le_bytes());
        let mut o = 8;
        for j in &self.joints {
            for v in [j.q, j.dq, j.tau, j.kp, j.kd] {
                put(&mut b, &mut o, v);
            }
        }
        b
    }
    pub fn decode(b: &[u8]) -> Option<Targets> {
        if b.len() != TARGET_LEN || b[..4] != TARGET_MAGIC {
            return None;
        }
        let mut t = Targets { seq: u32::from_le_bytes([b[4], b[5], b[6], b[7]]), ..Default::default() };
        let mut o = 8;
        for j in &mut t.joints {
            *j = JointTarget { q: get(b, &mut o), dq: get(b, &mut o), tau: get(b, &mut o), kp: get(b, &mut o), kd: get(b, &mut o) };
        }
        Some(t)
    }
}

/// What the loop is doing. Sent in every state packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum CoreMode {
    Passive = 0, // zero torque
    Active = 1,  // tracks targets
    Damping = 2, // targets stopped: joints braked
    Fault = 3,   // safety stop, latched
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CoreState {
    pub tick: u32,
    pub mode: u8,
    pub fault: u8,
    pub soc: u8,
    pub last_seq: u32,
    pub quat: [f32; 4],
    pub gyro: [f32; 3],
    pub accel: [f32; 3],
    pub q: [f32; JOINTS],
    pub dq: [f32; JOINTS],
    pub tau: [f32; JOINTS],
    pub feet: [i16; 4],
    /// Temperature of the hottest motor, degrees C. 0 in old recordings.
    pub hottest: i8,
    /// The handheld remote, None when it is off or out of reach.
    pub remote: Option<Remote>,
}

impl CoreState {
    pub fn encode(&self) -> [u8; STATE_LEN] {
        let mut b = [0u8; STATE_LEN];
        b[..4].copy_from_slice(&STATE_MAGIC);
        b[4..8].copy_from_slice(&self.tick.to_le_bytes());
        b[8] = self.mode;
        b[9] = self.fault;
        b[10] = self.soc;
        b[11] = self.hottest as u8;
        let mut o = 12;
        for v in self.quat.iter().chain(&self.gyro).chain(&self.accel).chain(&self.q).chain(&self.dq).chain(&self.tau) {
            put(&mut b, &mut o, *v);
        }
        for f in self.feet {
            b[o..o + 2].copy_from_slice(&f.to_le_bytes());
            o += 2;
        }
        b[o..o + 4].copy_from_slice(&self.last_seq.to_le_bytes());
        b[o + 4..].copy_from_slice(&Remote::pack(self.remote));
        b
    }
    pub fn decode(b: &[u8]) -> Option<CoreState> {
        if !matches!(b.len(), STATE_LEN | OLD_STATE_LEN) || b[..4] != STATE_MAGIC {
            return None;
        }
        let mut o = 12;
        let mut s = CoreState {
            tick: u32::from_le_bytes([b[4], b[5], b[6], b[7]]), mode: b[8], fault: b[9], soc: b[10], hottest: b[11] as i8, last_seq: 0,
            quat: [0.0; 4], gyro: [0.0; 3], accel: [0.0; 3], q: [0.0; JOINTS], dq: [0.0; JOINTS], tau: [0.0; JOINTS], feet: [0; 4], remote: Remote::unpack(&b[OLD_STATE_LEN..]),
        };
        for v in s.quat.iter_mut().chain(&mut s.gyro).chain(&mut s.accel).chain(&mut s.q).chain(&mut s.dq).chain(&mut s.tau) {
            *v = get(b, &mut o);
        }
        for f in &mut s.feet {
            *f = i16::from_le_bytes([b[o], b[o + 1]]);
            o += 2;
        }
        s.last_seq = u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
        Some(s)
    }
}

/// The leg angles from which driving may start, rad: hip outward, thigh, calf. That is the robot lying folded.
const FOLDED: [std::ops::RangeInclusive<f32>; 3] = [-0.5..=0.8, 1.0..=1.45, -2.9..=-2.6];

/// Is this leg folded? `leg`: 0 to 3, front right, front left, rear right, rear left. NaN is not.
pub fn leg_folded(leg: usize, q: [f32; 3]) -> bool { unfolded(leg, q).is_none() }

/// What must change on this leg before the robot may start, in words. None: nothing.
pub fn unfolded(leg: usize, q: [f32; 3]) -> Option<String> {
    let q = [if leg % 2 == 1 { q[0] } else { -q[0] }, q[1], q[2]];
    let k = (0..3).find(|&k| !FOLDED[k].contains(&q[k]))?;
    let low = q[k] < *FOLDED[k].start();
    let name = ["front right", "front left", "rear right", "rear left"][leg];
    let what = match (k, low) {
        _ if !q[k].is_finite() => "gives no angle",
        (0, true) => "leans inward, move it outward",
        (0, false) => "leans outward too far, move it inward",
        (1, true) => "has its knee too far back, move the knee forward and up",
        (1, false) => "has its knee too far forward, move the knee back",
        (_, true) => "is folded too tightly or its knee zero is wrong, open the knee a little",
        _ => "is not folded, close the knee",
    };
    let off = if low { FOLDED[k].start() - q[k] } else { q[k] - FOLDED[k].end() };
    Some(format!("the {name} leg {what} ({:.0} degrees)", off.to_degrees()))
}

/// Why go1-core stopped, in words. None: no fault. The order is that of go1-core's `Fault`.
pub fn fault_text(code: u8) -> Option<&'static str> {
    const TEXT: [&str; 14] = ["The body tilted too far", "A motor is too hot", "A joint moved too fast", "Bad joint target",
        "The motor board stopped answering", "Bad data from the motor board", "The walking program stopped sending",
        "Two programs sent commands", "Old command repeated", "Motion is switched off", "The control loop was too slow",
        "The robot did not lie flat at the start", "The battery is too low or unreadable", "Stopped by the remote"];
    match code { 0 => None, n => Some(TEXT.get(n as usize - 1).copied().unwrap_or("Unknown fault")) }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn says_which_leg_is_not_folded() {
        for leg in 0..4 { assert!(leg_folded(leg, [0.0, 1.2, -2.8])); }
        assert!(leg_folded(1, [0.6, 1.2, -2.8]) && !leg_folded(0, [0.6, 1.2, -2.8]), "outward is positive on the left only");
        assert_eq!(unfolded(0, [0.0, 1.2, -2.97]).unwrap(), "the front right leg is folded too tightly or its knee zero is wrong, open the knee a little (4 degrees)");
        assert!(unfolded(3, [0.0, 1.59, -2.8]).unwrap().contains("rear left leg has its knee too far forward"));
        assert!(!leg_folded(2, [0.0, f32::NAN, -2.8]));
    }
    #[test]
    fn round_trip() {
        let mut t = Targets { seq: 7, ..Default::default() };
        t.joints[11] = JointTarget { q: -1.8, dq: 0.5, tau: 2.0, kp: 20.0, kd: 0.5 };
        assert_eq!(Targets::decode(&t.encode()), Some(t));
        assert_eq!(Targets::decode(&[0u8; TARGET_LEN]), None);
        let s = CoreState {
            tick: 9, mode: 1, fault: 0, soc: 52, last_seq: 7, quat: [1.0, 0.0, 0.1, 0.2], gyro: [0.1, 0.2, 0.3], accel: [0.0, 0.0, 9.8],
            q: [0.5; JOINTS], dq: [-0.5; JOINTS], tau: [1.5; JOINTS], feet: [1, -2, 3, 4], hottest: 41, remote: Some(Remote { buttons: 5, ly: 1.0, ..Default::default() }),
        };
        assert_eq!(CoreState::decode(&s.encode()), Some(s));
        assert_eq!(CoreState::decode(&s.encode()[..OLD_STATE_LEN]), Some(CoreState { remote: None, ..s }));
    }
}
