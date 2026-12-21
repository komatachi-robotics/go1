//! Low-level (joint) protocol: LowCmd to the motor controller board, LowState back.
//! UDP 192.168.123.10:8007. This is the path for learned locomotion policies.
//!
//! While low-level commands are sent, Unitree's own controller must be out of the loop
//! (robot hung up or lying, sport mode off). Two controllers on one set of motors fight.
//!
//! Wire format of unitree_legged_sdk v3.8 (packed, little endian). Torque and gains are
//! fixed point: tau = N.m * 256 (i16), Kp = value * 32 (u16), Kd = value * 16 (u16).
//! The command encoder is tested against free-dog-sdk bytes. The state decoder offsets
//! are checked against a live Go1 Pro (joint angles, temperatures, battery, foot sensors).

use crate::{crc32_words, encrypt_crc};

pub const LOW_CMD_LEN: usize = 614;
/// Fields end at 807. A Go1 Pro (firmware 0.1.9) sends 820 bytes: 13 spare bytes follow.
pub const LOW_STATE_LEN: usize = 807;
pub const MOTOR_SERVO: u8 = 0x0A;
pub const MOTOR_DAMPING: u8 = 0x00;

/// Joint order on the wire: FR, FL, RR, RL, each hip, thigh, calf.
pub const JOINTS: usize = 12;

/// Hard limits applied in `encode`. A policy bug must not reach the motors unclamped.
pub const TAU_LIMIT: f32 = 23.7; // N.m, Go1 hip/thigh peak; calf is 35.55
pub const KP_LIMIT: f32 = 100.0;
pub const KD_LIMIT: f32 = 10.0;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MotorCmd {
    pub q: f32,   // target angle, rad
    pub dq: f32,  // target velocity, rad/s
    pub tau: f32, // feed-forward torque, N.m
    pub kp: f32,  // position gain, N.m/rad
    pub kd: f32,  // velocity gain, N.m/(rad/s)
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LowCmd {
    pub motors: [MotorCmd; JOINTS],
}

impl LowCmd {
    pub fn encode(&self) -> [u8; LOW_CMD_LEN] {
        let mut b = [0u8; LOW_CMD_LEN];
        b[0] = 0xFE;
        b[1] = 0xEF;
        b[2] = 0xFF; // levelFlag: low level
        b[20] = 0x3A; // bandWidth, as the SDK sends it
        b[21] = 0xC0;
        for i in 0..20 {
            let o = 22 + i * 27;
            b[o] = MOTOR_SERVO;
            let Some(m) = self.motors.get(i) else { continue };
            let fin = |v: f32| if v.is_finite() { v } else { 0.0 };
            b[o + 1..o + 5].copy_from_slice(&fin(m.q).to_le_bytes());
            b[o + 5..o + 9].copy_from_slice(&fin(m.dq).to_le_bytes());
            let tau = (fin(m.tau).clamp(-TAU_LIMIT, TAU_LIMIT) * 256.0).round() as i16;
            let kp = (fin(m.kp).clamp(0.0, KP_LIMIT) * 32.0).round() as u16;
            let kd = (fin(m.kd).clamp(0.0, KD_LIMIT) * 16.0).round() as u16;
            b[o + 9..o + 11].copy_from_slice(&tau.to_le_bytes());
            b[o + 11..o + 13].copy_from_slice(&kp.to_le_bytes());
            b[o + 13..o + 15].copy_from_slice(&kd.to_le_bytes());
        }
        let crc = encrypt_crc(crc32_words(&b[..LOW_CMD_LEN - 6]));
        b[LOW_CMD_LEN - 4..].copy_from_slice(&crc);
        b
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct MotorState {
    pub q: f32,
    pub dq: f32,
    pub tau: f32,
    pub temperature: i8,
}

#[derive(Clone, Debug)]
pub struct LowState {
    pub quat: [f32; 4], // w, x, y, z
    pub gyro: [f32; 3],
    pub accel: [f32; 3],
    pub rpy: [f32; 3],
    pub motors: [MotorState; JOINTS],
    pub battery: crate::bms::Battery,
    pub foot_force: [i16; 4],
    pub tick: u32,
    pub remote: [u8; 40],
}

fn f(b: &[u8], o: usize) -> f32 {
    f32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
}

impl LowState {
    pub fn decode(b: &[u8]) -> Option<LowState> {
        // Do not interpret setup, expanded or high-level records as compressed feedback.
        if !matches!(b.len(), LOW_STATE_LEN | 820) || !b.starts_with(&[0xfe, 0xef, 0xff]) {
            return None;
        }
        let battery = crate::bms::Battery::from_low(b[715..739].try_into().ok()?);
        let mut s = LowState {
            quat: [0.0; 4], gyro: [0.0; 3], accel: [0.0; 3], rpy: [0.0; 3],
            motors: [MotorState::default(); JOINTS], battery, foot_force: [0; 4], tick: 0, remote: [0; 40],
        };
        for i in 0..4 {
            s.quat[i] = f(b, 22 + i * 4);
        }
        for i in 0..3 {
            s.gyro[i] = f(b, 38 + i * 4);
            s.accel[i] = f(b, 50 + i * 4);
            s.rpy[i] = f(b, 62 + i * 4);
        }
        for i in 0..JOINTS {
            let o = 75 + i * 32;
            s.motors[i] = MotorState {
                q: f(b, o + 1),
                dq: f(b, o + 5),
                tau: i16::from_le_bytes([b[o + 11], b[o + 12]]) as f32 / 256.0,
                temperature: b[o + 23] as i8,
            };
        }
        for i in 0..4 {
            s.foot_force[i] = i16::from_le_bytes([b[739 + i * 2], b[740 + i * 2]]);
        }
        s.tick = u32::from_le_bytes([b[755], b[756], b[757], b[758]]);
        s.remote.copy_from_slice(&b[759..799]);
        Some(s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(b: &[u8]) -> String {
        b.iter().map(|x| format!("{x:02x}")).collect()
    }

    #[test]
    fn only_low_feedback_framing_can_supply_battery() {
        let mut frame = [0u8; 1087];
        frame[..3].copy_from_slice(&[0xfe, 0xef, 0xff]);
        frame[718] = 23;
        frame[729..735].fill(120);
        for n in [LOW_STATE_LEN, 820] {
            let bms = LowState::decode(&frame[..n]).unwrap().battery;
            assert_eq!(bms.soc, 23);
            assert_eq!(bms.pack_mv(), Some(23040));
        }
        for n in [0, 614, 806, 808, 819, 821, 937, 1087] {
            assert!(LowState::decode(&frame[..n]).is_none(), "length {n}");
        }
        for level in 0..=254 {
            frame[2] = level;
            assert!(LowState::decode(&frame[..820]).is_none(), "level {level}");
        }
    }

    /// Reference bytes from free-dog-sdk (lowCmd.buildCmd) for the same values.
    #[test]
    fn low_cmd_matches_reference() {
        let mut c = LowCmd::default();
        c.motors[2] = MotorCmd { q: -1.5, dq: 0.25, tau: 1.5, kp: 20.0, kd: 0.5 };
        c.motors[4] = MotorCmd { q: 0.8, dq: 0.0, tau: -2.25, kp: 4.5, kd: 3.0 };
        let b = c.encode();
        assert_eq!(hex(&b[..22]), "feefff00000000000000000000000000000000003ac0");
        assert_eq!(hex(&b[22 + 54..22 + 81]), "0a0000c0bf0000803e800180020800000000000000000000000000");
        assert_eq!(hex(&b[22 + 108..22 + 135]), "0acdcc4c3f00000000c0fd90003000000000000000000000000000");
        assert_eq!(hex(&b[606..]), "00000000a82be279");
    }

    #[test]
    fn limits_and_bad_numbers() {
        let mut c = LowCmd::default();
        c.motors[0] = MotorCmd { q: f32::NAN, dq: f32::INFINITY, tau: 500.0, kp: 9000.0, kd: -3.0 };
        let b = c.encode();
        assert_eq!(&b[23..31], &[0u8; 8]);
        assert_eq!(i16::from_le_bytes([b[31], b[32]]), (TAU_LIMIT * 256.0).round() as i16);
        assert_eq!(u16::from_le_bytes([b[33], b[34]]), (KP_LIMIT * 32.0) as u16);
        assert_eq!(u16::from_le_bytes([b[35], b[36]]), 0);
    }
}
