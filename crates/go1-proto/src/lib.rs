//! Unitree Go1 high-level UDP protocol (unitree_legged_sdk v3.8 wire format, packed structs).
//!
//! Non-Edu robots (Air/Pro) ignore motion commands unless the CRC has Unitree's
//! "encrypted" form. Edu robots accept it too, so we always send it.

pub mod lockout;
pub mod core;
pub mod policy;
pub mod low;

pub const HIGH_CMD_LEN: usize = 129;
pub const HIGH_STATE_LEN: usize = 1087;

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Idle = 0,
    ForceStand = 1,
    VelWalk = 2,
    StandDown = 5,
    StandUp = 6,
    Damping = 7,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HighCmd {
    pub mode: Mode,
    pub gait: u8, // 0 idle, 1 trot, 2 trot running, 3 climb stair, 4 trot obstacle
    pub vx: f32,
    pub vy: f32,
    pub yaw_speed: f32,
    /// Foot lift, metres relative to Unitree's default (about 0.08 m). Bigger steps over things.
    pub foot_raise: f32,
    /// Body height, metres relative to Unitree's default (about 0.28 m).
    pub body_height: f32,
}

impl HighCmd {
    pub const IDLE: HighCmd = HighCmd { mode: Mode::Idle, gait: 0, vx: 0.0, vy: 0.0, yaw_speed: 0.0, foot_raise: 0.0, body_height: 0.0 };

    pub fn encode(&self) -> [u8; HIGH_CMD_LEN] {
        let mut b = [0u8; HIGH_CMD_LEN];
        b[0] = 0xFE;
        b[1] = 0xEF;
        b[2] = 0xEE; // HIGHLEVEL
        b[22] = self.mode as u8;
        b[23] = self.gait;
        b[25..29].copy_from_slice(&self.foot_raise.to_le_bytes());
        b[29..33].copy_from_slice(&self.body_height.to_le_bytes());
        b[53..57].copy_from_slice(&self.vx.to_le_bytes());
        b[57..61].copy_from_slice(&self.vy.to_le_bytes());
        b[61..65].copy_from_slice(&self.yaw_speed.to_le_bytes());
        let crc = encrypt_crc(crc32_words(&b[..124]));
        b[125..129].copy_from_slice(&crc);
        b
    }
}

/// CRC-32/MPEG-2 table (polynomial 0x04C11DB7, MSB first), built at compile time.
const CRC_TABLE: [[u32; 256]; 8] = {
    let mut t = [0u32; 256];
    let mut i = 0;
    while i < 256 {
        let mut c = (i as u32) << 24;
        let mut k = 0;
        while k < 8 {
            c = if c & 0x8000_0000 != 0 { (c << 1) ^ 0x04C1_1DB7 } else { c << 1 };
            k += 1;
        }
        t[i] = c;
        i += 1;
    }
    // Slice k is the contribution of a byte followed by k zero bytes.
    let mut slices = [t; 8];
    let mut k = 1;
    while k < 8 {
        let mut i = 0;
        while i < 256 {
            let c = slices[k - 1][i];
            slices[k][i] = (c << 8) ^ t[(c >> 24) as usize];
            i += 1;
        }
        k += 1;
    }
    slices
};

/// Unitree CRC32: CRC-32/MPEG-2 over little-endian 32-bit words, each word fed MSB first, no final XOR.
pub fn crc32_words(data: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    // Process two little-endian words in parallel. Ignore any partial word.
    let mut pairs = data.chunks_exact(8);
    for pair in &mut pairs {
        let [a, b, c, d] = (crc ^ u32::from_le_bytes(pair[..4].try_into().unwrap())).to_le_bytes();
        crc = CRC_TABLE[4][a as usize] ^ CRC_TABLE[5][b as usize]
            ^ CRC_TABLE[6][c as usize] ^ CRC_TABLE[7][d as usize]
            ^ CRC_TABLE[0][pair[4] as usize] ^ CRC_TABLE[1][pair[5] as usize]
            ^ CRC_TABLE[2][pair[6] as usize] ^ CRC_TABLE[3][pair[7] as usize];
    }
    if let Some(word) = pairs.remainder().get(..4) {
        let [a, b, c, d] = (crc ^ u32::from_le_bytes(word.try_into().unwrap())).to_le_bytes();
        crc = CRC_TABLE[0][a as usize] ^ CRC_TABLE[1][b as usize]
            ^ CRC_TABLE[2][c as usize] ^ CRC_TABLE[3][d as usize];
    }
    crc
}

/// Bit-by-bit reference of the same CRC. Kept for the tests.
pub fn crc32_words_bitwise(data: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    for w in data.chunks_exact(4) {
        let word = u32::from_le_bytes([w[0], w[1], w[2], w[3]]);
        let mut bit: u32 = 1 << 31;
        while bit != 0 {
            let mut msb = crc & 0x8000_0000;
            crc <<= 1;
            if word & bit != 0 {
                msb ^= 0x8000_0000;
            }
            if msb != 0 {
                crc ^= 0x04C1_1DB7;
            }
            bit >>= 1;
        }
    }
    crc
}

/// Replace the CRC of a 129-byte HighCmd with the encrypted form. Returns false for other packets.
pub fn fix_high_cmd_crc(pkt: &mut [u8]) -> bool {
    if pkt.len() != HIGH_CMD_LEN {
        return false;
    }
    let crc = encrypt_crc(crc32_words(&pkt[..124]));
    pkt[125..129].copy_from_slice(&crc);
    true
}

/// The CRC form that Air/Pro firmware requires: XOR with a constant, then rotate the bytes.
pub fn encrypt_crc(crc: u32) -> [u8; 4] {
    let d = (crc ^ 0xEDCA_B9DE).to_le_bytes();
    [d[1], d[2], d[3], d[0]]
}

#[derive(Clone, Debug, Default)]
pub struct Motor {
    pub q: f32,
    pub dq: f32,
    pub tau: f32,
    pub temperature: i8,
}

#[derive(Clone, Debug, Default)]
pub struct HighState {
    pub rpy: [f32; 3],
    pub gyro: [f32; 3],
    pub accel: [f32; 3],
    pub motors: Vec<Motor>, // 12 leg joints: FR, FL, RR, RL x (hip, thigh, calf)
    pub soc: u8,
    pub current_ma: i32,
    pub cycles: u16,
    pub cell_mv: [u16; 10],
    pub foot_force: [i16; 4],
    pub mode: u8,
    pub gait: u8,
    pub position: [f32; 3],
    pub body_height: f32,
    pub velocity: [f32; 3],
    pub yaw_speed: f32,
    pub range_obstacle: [f32; 4],
}

fn f(b: &[u8], o: usize) -> f32 {
    f32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
}
fn f3(b: &[u8], o: usize) -> [f32; 3] {
    [f(b, o), f(b, o + 4), f(b, o + 8)]
}

impl HighState {
    pub fn decode(b: &[u8]) -> Option<HighState> {
        if b.len() != HIGH_STATE_LEN || b[0] != 0xFE || b[1] != 0xEF {
            return None;
        }
        const MOTORS: usize = 75; // after 22-byte header + 53-byte IMU
        const MOTOR_LEN: usize = 38;
        const BMS: usize = MOTORS + 20 * MOTOR_LEN; // 835
        let motors = (0..12)
            .map(|i| {
                let o = MOTORS + i * MOTOR_LEN;
                Motor { q: f(b, o + 1), dq: f(b, o + 5), tau: f(b, o + 13), temperature: b[o + 29] as i8 }
            })
            .collect();
        let mut cell_mv = [0u16; 10];
        for (i, c) in cell_mv.iter_mut().enumerate() {
            *c = u16::from_le_bytes([b[BMS + 14 + 2 * i], b[BMS + 15 + 2 * i]]);
        }
        let mut foot_force = [0i16; 4];
        for (i, v) in foot_force.iter_mut().enumerate() {
            *v = i16::from_le_bytes([b[869 + 2 * i], b[870 + 2 * i]]);
        }
        Some(HighState {
            gyro: f3(b, 38),
            accel: f3(b, 50),
            rpy: f3(b, 62),
            motors,
            soc: b[BMS + 3],
            current_ma: i32::from_le_bytes([b[BMS + 4], b[BMS + 5], b[BMS + 6], b[BMS + 7]]),
            cycles: u16::from_le_bytes([b[BMS + 8], b[BMS + 9]]),
            cell_mv,
            foot_force,
            mode: b[885],
            gait: b[890],
            position: f3(b, 895),
            body_height: f(b, 907),
            velocity: f3(b, 911),
            yaw_speed: f(b, 923),
            range_obstacle: [f(b, 927), f(b, 931), f(b, 935), f(b, 939)],
        })
    }
}

#[cfg(test)]
mod tests {
    /// Reference from free-dog-sdk: stair gait, foot lift +0.05, body -0.04, vx 0.3.
    #[test]
    fn gait_fields_match_reference() {
        let c = super::HighCmd { mode: super::Mode::VelWalk, gait: 3, vx: 0.3, foot_raise: 0.05, body_height: -0.04, ..super::HighCmd::IDLE }.encode();
        let hex: String = c[20..66].iter().map(|x| format!("{x:02x}")).collect();
        assert_eq!(hex, "0000020300cdcc4c3d0ad723bd00000000000000000000000000000000000000009a99993e000000000000000000");
    }
    use super::*;

    #[test]
    fn cmd_layout() {
        let c = HighCmd { mode: Mode::VelWalk, gait: 1, vx: 0.1, ..HighCmd::IDLE }.encode();
        assert_eq!(c.len(), 129);
        assert_eq!(&c[..3], &[0xFE, 0xEF, 0xEE]);
        assert_eq!(c[22], 2);
        assert_eq!(f(&c, 53), 0.1);
    }

    /// Reference packet produced by free-dog-sdk (highCmd, levelFlag 0xEE, mode 2, vx 0.1, encrypt=True).
    #[test]
    fn crc_matches_reference() {
        let c = HighCmd { mode: Mode::VelWalk, gait: 0, vx: 0.1, ..HighCmd::IDLE }.encode();
        assert_eq!(&c[125..129], &REFERENCE_CRC);
    }
    const REFERENCE_CRC: [u8; 4] = [149, 50, 50, 194];

    #[test]
    fn table_crc_equals_bitwise() {
        let mut data = [0u8; 124];
        let mut x: u32 = 0x1234_5678;
        for round in 0..200 {
            for b in data.iter_mut() {
                x ^= x << 13; x ^= x >> 17; x ^= x << 5;
                *b = x as u8;
            }
            assert_eq!(crc32_words(&data), crc32_words_bitwise(&data), "round {round}");
        }
    }

    #[test]
    fn crc_matches_all_prefixes_through_low_cmd() {
        let data: [u8; low::LOW_CMD_LEN] = std::array::from_fn(|i| (i * 157 + i / 7) as u8);
        for len in 0..=data.len() {
            assert_eq!(crc32_words(&data[..len]), crc32_words_bitwise(&data[..len]), "len {len}");
        }
    }

    #[test]
    fn fix_crc_only_touches_high_cmd() {
        let mut c = HighCmd { mode: Mode::VelWalk, gait: 0, vx: 0.1, ..HighCmd::IDLE }.encode();
        c[125..129].copy_from_slice(&[0; 4]);
        assert!(fix_high_cmd_crc(&mut c));
        assert_eq!(&c[125..129], &REFERENCE_CRC);
        let mut other = [0u8; 64];
        assert!(!fix_high_cmd_crc(&mut other));
    }
}
