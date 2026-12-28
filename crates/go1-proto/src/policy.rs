//! Command link between go1d and `go1-policy serve`: fixed binary UDP packets, little-endian.
//! go1d sends a PolicyCmd at 50 Hz; the server answers each tick with a PolicyStatus.

pub const POLICY_PORT: u16 = 8011;
pub const CMD_MAGIC: [u8; 4] = *b"G1PC";
pub const STATUS_MAGIC: [u8; 4] = *b"G1PS";
pub const CMD_LEN: usize = 36;
const JOINTS_AT: usize = 64 + crate::remote::PACKED;
const TOUCH_AT: usize = JOINTS_AT + 48;
pub const STATUS_LEN: usize = TOUCH_AT + 8 + 48 + 12;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum Action {
    /// Send no targets: go1-core goes limp (or brakes if it was driving).
    #[default]
    Passive = 0,
    Stand = 1,
    Walk = 2,
    LieDown = 3,
    /// One jump from standing: `height` = rise, `vx` = length, m. Send another action before the next jump.
    Jump = 4,
    /// After a tilt stop: one try to get up. Send another action before the next try.
    GetUp = 5,
    /// One of TRICKS, number `gait`, from standing. Send another action before the next one; it also ends a trick early.
    Trick = 6,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum Phase {
    #[default]
    Passive = 0,
    StandingUp = 1,
    Standing = 2,
    Walking = 3,
    LyingDown = 4,
    /// Fault, stale state or tilt: stopped sending; go1-core brakes. Restart go1-core and the server to clear.
    Stopped = 5,
    Jumping = 6,
    GettingUp = 7,
    Trick = 8,
}

impl Phase {
    pub fn from_u8(v: u8) -> Phase {
        match v { 1 => Phase::StandingUp, 2 => Phase::Standing, 3 => Phase::Walking, 4 => Phase::LyingDown, 5 => Phase::Stopped, 6 => Phase::Jumping, 7 => Phase::GettingUp, 8 => Phase::Trick, _ => Phase::Passive }
    }
    pub fn name(self) -> &'static str {
        ["passive", "standing_up", "standing", "walking", "lying_down", "stopped", "jumping", "getting_up", "trick"][self as usize]
    }
}

/// Body against the standing pose, feet planted: forward, left, up, m, then roll, pitch (positive is nose down) and turn, rad.
pub type Pose = [f32; 6];
/// One foot off the floor: which leg (0 front right, 1 front left, 2 rear right, 3 rear left), then for each pose of the
/// trick where that foot is against its place on the floor: forward, left, up, m.
pub type Lift = (usize, &'static [[f32; 3]]);
/// Tricks on three legs. The others keep all feet planted.
pub const LIFTS: [(&str, Lift); 1] = [
    ("wave", (0, &[[0.; 3], [0.16, 0., 0.24], [0.16, 0.07, 0.25], [0.16, 0., 0.25], [0.16, 0.07, 0.25], [0.16, 0., 0.25], [0.16, 0., 0.24], [0.; 3], [0.; 3]])),
];
/// Tricks on two diagonal legs, run by the balance network: which side goes up (1: right front and left hind), and the seconds it stays up.
pub const BALANCES: [(&str, f32, f32); 2] = [("diagonal_right", 1., 4.), ("diagonal_left", -1., 4.)];
/// Before that the legs get stiff, then it stands on four legs with the balance network; after it too, s.
pub const BALANCE_STIFFEN: f32 = 0.6;
pub const BALANCE_WAIT: f32 = 0.5;
pub const BALANCE_REST: f32 = 1.4;
/// Name, and the poses with the time to reach each, s. The last pose is standing.
pub const TRICKS: [(&str, &[(Pose, f32)]); 12] = [
    ("bow", &[([0., 0., -0.03, 0., 0.32, 0.], 1.2), ([0., 0., -0.03, 0., 0.32, 0.], 0.8), ([0.; 6], 1.2)]),
    ("sit", &[([0., 0., -0.06, 0., -0.42, 0.], 1.6), ([0., 0., -0.06, 0., -0.42, 0.], 2.0), ([0.; 6], 1.6)]),
    ("wiggle", &[([0., 0., 0., 0., 0., 0.18], 0.4), ([0., 0., 0., 0., 0., -0.18], 0.6), ([0., 0., 0., 0., 0., 0.18], 0.6),
        ([0., 0., 0., 0., 0., -0.18], 0.6), ([0., 0., 0., 0., 0., 0.18], 0.6), ([0.; 6], 0.5)]),
    ("look_around", &[([0., 0., 0., 0., -0.2, 0.25], 1.0), ([0., 0., 0., 0., -0.2, 0.25], 0.5), ([0., 0., 0., 0., -0.2, -0.25], 1.4),
        ([0., 0., 0., 0., -0.2, -0.25], 0.5), ([0.; 6], 1.0)]),
    ("dance", &[([0., 0.03, -0.04, 0.12, 0., 0.], 0.5), ([0., -0.03, 0., -0.12, 0., 0.], 0.6), ([0., 0.03, -0.04, 0.12, 0., 0.], 0.6), ([0., -0.03, 0., -0.12, 0., 0.], 0.6),
        ([0., 0., -0.07, 0., 0., 0.15], 0.6), ([0., 0., 0., 0., 0., -0.15], 0.6), ([0., 0., -0.07, 0., 0., 0.15], 0.6), ([0.; 6], 0.7)]),
    // Fast ones.
    ("pushups", &[([0., 0., -0.06, 0., 0., 0.], 0.35), ([0., 0., 0., 0., 0., 0.], 0.35), ([0., 0., -0.06, 0., 0., 0.], 0.35), ([0., 0., 0., 0., 0., 0.], 0.35), ([0., 0., -0.06, 0., 0., 0.], 0.35), ([0., 0., 0., 0., 0., 0.], 0.35), ([0., 0., -0.06, 0., 0., 0.], 0.35), ([0., 0., 0., 0., 0., 0.], 0.35)]),
    ("twist", &[([0., 0., -0.03, 0., 0., 0.15], 0.35), ([0., 0., -0.03, 0., 0., -0.15], 0.4), ([0., 0., -0.03, 0., 0., 0.15], 0.4), ([0., 0., -0.03, 0., 0., -0.15], 0.4), ([0., 0., -0.03, 0., 0., 0.15], 0.4), ([0., 0., -0.03, 0., 0., -0.15], 0.4), ([0., 0., -0.03, 0., 0., 0.15], 0.4), ([0., 0., -0.03, 0., 0., -0.15], 0.4), ([0., 0., -0.03, 0., 0., 0.15], 0.4), ([0., 0., 0., 0., 0., 0.], 0.4)]),
    ("roll", &[([0.02, 0., -0.03, 0., 0.12, 0.], 0.35), ([0., 0.02, -0.03, 0.12, 0., 0.], 0.35), ([-0.02, 0., -0.03, 0., -0.12, 0.], 0.35), ([0., -0.02, -0.03, -0.12, 0., 0.], 0.35), ([0.02, 0., -0.03, 0., 0.12, 0.], 0.35), ([0., 0.02, -0.03, 0.12, 0., 0.], 0.35), ([-0.02, 0., -0.03, 0., -0.12, 0.], 0.35), ([0., -0.02, -0.03, -0.12, 0., 0.], 0.35), ([0.02, 0., -0.03, 0., 0.12, 0.], 0.35), ([0., 0.02, -0.03, 0.12, 0., 0.], 0.35), ([-0.02, 0., -0.03, 0., -0.12, 0.], 0.35), ([0., -0.02, -0.03, -0.12, 0., 0.], 0.35), ([0., 0., 0., 0., 0., 0.], 0.45)]),
    ("party", &[([0., 0.025, -0.04, 0.12, 0., 0.08], 0.4), ([0., -0.025, 0., -0.12, 0., -0.08], 0.4), ([0., 0.025, -0.04, 0.12, 0., 0.08], 0.4), ([0., -0.025, 0., -0.12, 0., -0.08], 0.4), ([0., 0.025, -0.04, 0.12, 0., 0.08], 0.4), ([0., -0.025, 0., -0.12, 0., -0.08], 0.4), ([0.02, 0., -0.05, 0., 0.13, 0.], 0.4), ([-0.02, 0., -0.01, 0., -0.13, 0.], 0.4), ([0.02, 0., -0.05, 0., 0.13, 0.], 0.4), ([-0.02, 0., -0.01, 0., -0.13, 0.], 0.4), ([0.02, 0., -0.05, 0., 0.13, 0.], 0.4), ([-0.02, 0., -0.01, 0., -0.13, 0.], 0.4), ([0., 0., -0.06, 0., 0., 0.13], 0.4), ([0., 0., 0., 0., 0., -0.13], 0.4), ([0., 0., -0.06, 0., 0., 0.13], 0.4), ([0., 0., 0., 0., 0., -0.13], 0.4), ([0., 0., 0., 0., 0., 0.], 0.45)]),
    // On three legs, see LIFTS.
    ("wave", &[([-0.08, 0.045, 0., 0., 0., 0.], 0.8), ([-0.08, 0.045, 0., 0., 0., 0.], 0.7), ([-0.08, 0.045, 0., 0., 0., 0.], 0.35), ([-0.08, 0.045, 0., 0., 0., 0.], 0.35), ([-0.08, 0.045, 0., 0., 0., 0.], 0.35), ([-0.08, 0.045, 0., 0., 0., 0.], 0.35), ([-0.08, 0.045, 0., 0., 0., 0.], 0.5), ([-0.08, 0.045, 0., 0., 0., 0.], 0.7), ([0., 0., 0., 0., 0., 0.], 0.7)]),
    // On two legs, see BALANCES: only the time counts here.
    ("diagonal_right", &[([0.; 6], 6.5)]),
    ("diagonal_left", &[([0.; 6], 6.5)]),
];

/// Gait index: 0 trot, 1 pronk (hop), 2 pace, 3 bound.
pub const GAIT_NAMES: [&str; 4] = ["trot", "pronk", "pace", "bound"];

#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct PolicyCmd {
    pub seq: u32,
    pub action: Action,
    pub gait: u8,
    pub vx: f32,
    pub vy: f32,
    pub yaw: f32,
    pub freq: f32,
    pub foot: f32,
    pub height: f32,
}

fn f(b: &[u8], o: usize) -> f32 { f32::from_le_bytes(b[o..o + 4].try_into().unwrap()) }

impl PolicyCmd {
    pub fn encode(&self) -> [u8; CMD_LEN] {
        let mut b = [0u8; CMD_LEN];
        b[..4].copy_from_slice(&CMD_MAGIC);
        b[4..8].copy_from_slice(&self.seq.to_le_bytes());
        b[8] = self.action as u8;
        b[9] = self.gait;
        for (i, v) in [self.vx, self.vy, self.yaw, self.freq, self.foot, self.height].iter().enumerate() {
            b[12 + i * 4..16 + i * 4].copy_from_slice(&v.to_le_bytes());
        }
        b
    }
    pub fn decode(b: &[u8]) -> Option<PolicyCmd> {
        if b.len() != CMD_LEN || b[..4] != CMD_MAGIC { return None; }
        let action = match b[8] { 0 => Action::Passive, 1 => Action::Stand, 2 => Action::Walk, 3 => Action::LieDown, 4 => Action::Jump, 5 => Action::GetUp, 6 => Action::Trick, _ => return None };
        let c = PolicyCmd {
            seq: u32::from_le_bytes(b[4..8].try_into().unwrap()), action, gait: b[9],
            vx: f(b, 12), vy: f(b, 16), yaw: f(b, 20), freq: f(b, 24), foot: f(b, 28), height: f(b, 32),
        };
        let known = if action == Action::Trick { TRICKS.len() } else { GAIT_NAMES.len() };
        if c.gait as usize >= known || ![c.vx, c.vy, c.yaw, c.freq, c.foot, c.height].iter().all(|v| v.is_finite()) { return None; }
        Some(c)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct PolicyStatus {
    pub seq: u32,
    pub phase: Phase,
    pub core_fault: u8,
    pub soc: u8,
    pub rpy: [f32; 3],
    pub gyro: [f32; 3],
    pub tick: u32,
    /// Leg odometry in the frame of the start pose: position, m, and speed, m/s. x forward, y left, z up.
    pub position: [f32; 3],
    pub velocity: [f32; 3],
    pub remote: Option<crate::remote::Remote>,
    /// Joint angles, rad: front right, front left, rear right, rear left; hip, thigh, calf.
    pub joints: [f32; 12],
    /// Torque of the same joints, N.m, and the raw value of the four foot sensors.
    pub torque: [f32; 12],
    pub feet: [i16; 4],
    pub accel: [f32; 3],
    /// Temperature of the hottest motor, degrees C.
    pub hottest: i8,
}

impl PolicyStatus {
    pub fn encode(&self) -> [u8; STATUS_LEN] {
        let mut b = [0u8; STATUS_LEN];
        b[..4].copy_from_slice(&STATUS_MAGIC);
        b[4..8].copy_from_slice(&self.seq.to_le_bytes());
        b[8] = self.phase as u8;
        b[9] = self.core_fault;
        b[10] = self.soc;
        for i in 0..3 {
            b[12 + i * 4..16 + i * 4].copy_from_slice(&self.rpy[i].to_le_bytes());
            b[24 + i * 4..28 + i * 4].copy_from_slice(&self.gyro[i].to_le_bytes());
            b[40 + i * 4..44 + i * 4].copy_from_slice(&self.position[i].to_le_bytes());
            b[52 + i * 4..56 + i * 4].copy_from_slice(&self.velocity[i].to_le_bytes());
        }
        b[36..40].copy_from_slice(&self.tick.to_le_bytes());
        b[64..JOINTS_AT].copy_from_slice(&crate::remote::Remote::pack(self.remote));
        for (i, q) in self.joints.iter().enumerate() { b[JOINTS_AT + i * 4..JOINTS_AT + 4 + i * 4].copy_from_slice(&q.to_le_bytes()); }
        b[11] = self.hottest as u8;
        for (i, v) in self.feet.iter().enumerate() { b[TOUCH_AT + i * 2..TOUCH_AT + 2 + i * 2].copy_from_slice(&v.to_le_bytes()); }
        for (i, v) in self.torque.iter().chain(&self.accel).enumerate() { b[TOUCH_AT + 8 + i * 4..TOUCH_AT + 12 + i * 4].copy_from_slice(&v.to_le_bytes()); }
        b
    }
    pub fn decode(b: &[u8]) -> Option<PolicyStatus> {
        if b.len() != STATUS_LEN || b[..4] != STATUS_MAGIC { return None; }
        Some(PolicyStatus {
            seq: u32::from_le_bytes(b[4..8].try_into().unwrap()), phase: Phase::from_u8(b[8]), core_fault: b[9], soc: b[10],
            rpy: [f(b, 12), f(b, 16), f(b, 20)], gyro: [f(b, 24), f(b, 28), f(b, 32)],
            tick: u32::from_le_bytes(b[36..40].try_into().unwrap()),
            position: [f(b, 40), f(b, 44), f(b, 48)], velocity: [f(b, 52), f(b, 56), f(b, 60)],
            remote: crate::remote::Remote::unpack(&b[64..JOINTS_AT]),
            joints: std::array::from_fn(|i| f(b, JOINTS_AT + i * 4)), hottest: b[11] as i8,
            feet: std::array::from_fn(|i| i16::from_le_bytes([b[TOUCH_AT + i * 2], b[TOUCH_AT + 1 + i * 2]])),
            torque: std::array::from_fn(|i| f(b, TOUCH_AT + 8 + i * 4)), accel: std::array::from_fn(|i| f(b, TOUCH_AT + 56 + i * 4)),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn round_trip_and_rejects() {
        let c = PolicyCmd { seq: 7, action: Action::Walk, gait: 1, vx: 0.3, vy: -0.1, yaw: 0.2, freq: 3.0, foot: 0.08, height: 0.0 };
        assert_eq!(PolicyCmd::decode(&c.encode()), Some(c));
        let mut b = c.encode(); b[9] = 4; assert_eq!(PolicyCmd::decode(&b), None);
        let mut b = c.encode(); b[12..16].copy_from_slice(&f32::NAN.to_le_bytes()); assert_eq!(PolicyCmd::decode(&b), None);
        let mut b = c.encode(); b[8] = 9; assert_eq!(PolicyCmd::decode(&b), None);
        assert_eq!(PolicyCmd::decode(&c.encode()[..35]), None);
        let s = PolicyStatus { seq: 9, phase: Phase::Walking, core_fault: 0, soc: 80, rpy: [0.1, -0.2, 1.0], gyro: [0.0, 0.5, 0.0], tick: 1234, position: [1.0, -2.0, 0.3], velocity: [0.5, 0.1, -0.1], remote: Some(Default::default()), joints: std::array::from_fn(|i| i as f32),
            torque: std::array::from_fn(|i| -(i as f32)), feet: [5, -6, 7, 8], accel: [0.1, 0.2, 9.8], hottest: 38 };
        assert_eq!(PolicyStatus::decode(&s.encode()), Some(s));
        let (c, s) = (PolicyCmd { action: Action::Jump, ..c }, PolicyStatus { phase: Phase::Jumping, ..s });
        assert_eq!((PolicyCmd::decode(&c.encode()), PolicyStatus::decode(&s.encode())), (Some(c), Some(s)));
        assert_eq!(s.phase.name(), "jumping");
        for gait in 0..TRICKS.len() as u8 { let t = PolicyCmd { action: Action::Trick, gait, ..c }; assert_eq!(PolicyCmd::decode(&t.encode()), Some(t)); }
        assert_eq!(PolicyCmd::decode(&PolicyCmd { action: Action::Trick, gait: TRICKS.len() as u8, ..c }.encode()), None);
        let s = PolicyStatus { phase: Phase::Trick, ..s };
        assert_eq!(PolicyStatus::decode(&s.encode()).unwrap().phase.name(), "trick");
    }
}
