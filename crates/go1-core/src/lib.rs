//! The safety layer of the joint loop. Pure logic, no I/O: state and targets in, motor command out.
//! Everything a policy sends passes through `Safety::step`. A wrong policy output must end in a
//! braked robot, not in a hard hit.

use go1_proto::core::{CoreMode, Targets};
use go1_proto::low::{LowCmd, LowState, MotorCmd, JOINTS};

/// Position limits per joint type (hip, thigh, calf), a margin inside the mechanical stops.
pub const Q_MIN: [f32; 3] = [-0.80, -0.60, -2.70];
pub const Q_MAX: [f32; 3] = [0.80, 3.90, -0.92];
pub const KP_MAX: f32 = 80.0;
pub const KD_MAX: f32 = 8.0;
pub const TAU_MAX: [f32; 3] = [20.0, 20.0, 30.0];
/// Brake gain when targets stop or a fault trips.
pub const KD_BRAKE: f32 = 3.0;
/// A target older than this is not used.
pub const TARGET_TIMEOUT_MS: u32 = 100;
/// Joint target speed limit, and the lower limit used in the first second after activation.
pub const RATE_MAX: f32 = 25.0;
pub const RATE_SOFT: f32 = 1.5;
pub const SOFT_START_S: f32 = 1.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Fault {
    None = 0,
    Tilt = 1,       // body rolled or pitched past the limit
    Hot = 2,        // a motor is too hot
    Speed = 3,      // a joint moves faster than a healthy motor can
    BadTarget = 4,  // NaN or infinity in a target
    StateLost = 5,  // the motor board stopped answering
    InvalidState = 6,
    TargetLost = 7,
    Conflict = 8,
    Replay = 9,
    Disarmed = 10,
    LoopStall = 11,
    StartupPose = 12,
    Battery = 13,
    Remote = 14, // stop buttons on the handheld remote
}

/// Simulation reserve matches the diagnostic thresholds. Never infer SOC from voltage.
pub fn battery_ready(st: &LowState, active: bool) -> bool {
    go1_proto::core::charge_permits_motion(st.battery.soc, active) && st.battery.pack_mv().is_some()
}

/// Envelope for the settled MuJoCo lying fixture only. This cannot establish
/// encoder zero, contact with a real floor or the absence of other controllers.
pub fn startup_pose(st: &LowState) -> bool {
    st.rpy[..2].iter().all(|v| v.abs() < 0.1)
        && st.quat[1].hypot(st.quat[2]) < 0.05
        && st.gyro.iter().all(|v| v.abs() < 0.15)
        && st.motors.iter().all(|m| m.dq.abs() < 0.3)
        && st.motors.chunks_exact(3).enumerate().all(|(i, leg)| {
            // After a stop the hips lie up to 0.5 rad outward (left legs: positive). Inward the legs would cross.
            let outward = if i % 2 == 1 { leg[0].q } else { -leg[0].q };
            (-0.5..0.8).contains(&outward)
                && (1.0..=1.45).contains(&leg[1].q)
                && (-2.9..=-2.6).contains(&leg[2].q)
        })
}

/// Gentle: joint speed, rad/s, and position torque, N.m. The legs weigh about 1 to 2 N.m at the hip.
const GENTLE_RATE: f32 = 0.5;
const GENTLE_KP: f32 = 15.0;
const GENTLE_TAU: f32 = 5.0;
/// On a stand limp legs fall inward and cross. The hips open to this angle first, then the legs unfold.
const GENTLE_HIP: f32 = 0.25;

/// Longest try to get up, s. The tilt limit returns after RISEN_S within 0.4 rad of upright.
pub const RISE_LIMIT_S: f32 = 6.0;
const RISEN_S: f32 = 0.3;
const RISEN_COS: f32 = 0.92;

pub struct Limits {
    pub tilt_rad: f32,
    pub temp_c: i8,
    pub speed: f32,
}
impl Default for Limits {
    fn default() -> Self {
        Limits { tilt_rad: 0.8, temp_c: 80, speed: 40.0 }
    }
}

pub struct Safety {
    pub limits: Limits,
    dt: f32,
    mode: CoreMode,
    fault: Fault,
    cmd_q: [f32; JOINTS], // last commanded angle, the base of the rate limit
    active_s: f32,
    /// Getting up after a fall: seconds so far, and seconds upright. The tilt limit is off meanwhile.
    rising: Option<(f32, f32)>,
    /// First tests on a stand: slow, weak, and any still start pose.
    gentle: bool,
}

impl Safety {
    pub fn new(hz: f32) -> Safety {
        Safety { limits: Limits::default(), dt: 1.0 / hz, mode: CoreMode::Passive, fault: Fault::None, cmd_q: [0.0; JOINTS], active_s: 0.0, rising: None, gentle: false }
    }
    pub fn gentle(hz: f32) -> Safety { Safety { gentle: true, ..Safety::new(hz) } }

    /// May driving start from here? Normally only lying folded. On a stand: level, still, joints in range.
    pub fn start_ok(&self, st: &LowState) -> bool {
        if !self.gentle { return startup_pose(st); }
        st.rpy[..2].iter().all(|v| v.abs() < 0.25)
            && st.gyro.iter().all(|v| v.abs() < 0.15)
            && st.motors.iter().enumerate().all(|(i, m)| m.dq.abs() < 0.3 && (Q_MIN[i % 3] - 0.2..=Q_MAX[i % 3] + 0.2).contains(&m.q))
    }

    pub fn mode(&self) -> CoreMode { self.mode }
    pub fn fault(&self) -> Fault { self.fault }

    pub fn rising(&self) -> bool { self.rising.is_some() }

    /// Allow one try to get up. Only after a tilt stop, and only when the robot lies still.
    pub fn recover(&mut self, st: &LowState) -> bool {
        if self.fault != Fault::Tilt || !st.gyro.iter().all(|v| v.abs() < 0.5) || !st.motors.iter().all(|m| m.dq.abs() < 1.0) {
            return false;
        }
        (self.fault, self.mode, self.rising) = (Fault::None, CoreMode::Passive, Some((0.0, 0.0)));
        true
    }

    /// End driving without a fault. Only when the robot lies folded and still; else the target timeout brakes it.
    pub fn release(&mut self, st: &LowState) -> bool {
        if self.mode != CoreMode::Active || !self.start_ok(st) { return false; }
        (self.mode, self.active_s, self.rising) = (CoreMode::Passive, 0.0, None);
        true
    }

    pub fn trip(&mut self, f: Fault) -> LowCmd {
        if self.mode == CoreMode::Fault { return brake(); }
        self.fault = f;
        self.mode = CoreMode::Fault;
        self.rising = None;
        brake()
    }

    pub fn state_fault(&self, st: &LowState) -> Option<Fault> {
        let norm: f32 = st.quat.iter().map(|q| q*q).sum();
        if !(1..=100).contains(&st.battery.soc) || !(0.95..=1.05).contains(&norm)
            || !st.rpy.iter().chain(&st.gyro).chain(&st.accel).all(|x| x.is_finite())
            || st.motors.iter().any(|m| !m.q.is_finite() || !m.dq.is_finite() || !m.tau.is_finite())
            || st.motors.iter().all(|m| m.q == 0.0) {
            return Some(Fault::InvalidState);
        }
        if self.mode == CoreMode::Active && !battery_ready(st, true) {
            return Some(Fault::Battery);
        }
        // Check both representations. Inverted quaternions can fool asin-based tilt checks.
        let up = 1.0 - 2.0 * (st.quat[1].powi(2) + st.quat[2].powi(2)) / norm;
        if self.rising.is_none() && (up < self.limits.tilt_rad.cos() || st.rpy[0].abs() > self.limits.tilt_rad || st.rpy[1].abs() > self.limits.tilt_rad) {
            return Some(Fault::Tilt);
        }
        for m in &st.motors {
            if m.temperature >= self.limits.temp_c {
                return Some(Fault::Hot);
            }
            if m.dq.abs() > self.limits.speed {
                return Some(Fault::Speed);
            }
        }
        None
    }

    /// One tick. `state` None means no fresh state for too long. `target_age_ms` is the age of `targets`.
    pub fn step(&mut self, state: Option<&LowState>, targets: Option<(&Targets, u32)>) -> LowCmd {
        if self.mode == CoreMode::Fault {
            return brake();
        }
        let Some(st) = state else {
            // Without state we know nothing. Brake if we were driving; stay limp if we were not.
            return if self.mode == CoreMode::Passive { LowCmd::default() } else { self.trip(Fault::StateLost) };
        };
        if let Some(fault) = self.state_fault(st) { return self.trip(fault); }
        let Some((t, _)) = targets.filter(|(_, age)| *age <= TARGET_TIMEOUT_MS) else {
            // No fresh target: brake after active driving, else stay limp.
            if self.mode == CoreMode::Active {
                return self.trip(Fault::TargetLost);
            }
            return LowCmd::default();
        };
        if !t.is_finite() {
            return self.trip(Fault::BadTarget);
        }
        if self.mode != CoreMode::Active {
            if !battery_ready(st, false) { return self.trip(Fault::Battery); }
            // Start from where the joints are, so the first command asks for no jump.
            for (c, m) in self.cmd_q.iter_mut().zip(&st.motors) {
                *c = m.q;
            }
            // Getting up needs full joint speed at once: the policy was trained that way.
            self.active_s = if self.rising() { SOFT_START_S } else { 0.0 };
            self.mode = CoreMode::Active;
        }
        self.active_s += self.dt;
        if let Some((t, upright)) = self.rising {
            let up = 1.0 - 2.0 * (st.quat[1].powi(2) + st.quat[2].powi(2));
            let upright = if up > RISEN_COS { upright + self.dt } else { 0.0 };
            if t > RISE_LIMIT_S { return self.trip(Fault::Tilt); }
            self.rising = (upright < RISEN_S).then_some((t + self.dt, upright));
        }
        let rate = if self.gentle { GENTLE_RATE } else if self.active_s < SOFT_START_S { RATE_SOFT } else { RATE_MAX };
        let max_step = rate * self.dt;
        let mut cmd = LowCmd::default();
        let crossed = self.gentle && st.motors.iter().step_by(3).any(|m| m.q.abs() > GENTLE_HIP);
        for i in 0..JOINTS {
            let (k, j) = (i % 3, &t.joints[i]);
            let want = if crossed && k != 0 { self.cmd_q[i] } else { j.q.clamp(Q_MIN[k], Q_MAX[k]) };
            let q = self.cmd_q[i] + (want - self.cmd_q[i]).clamp(-max_step, max_step);
            self.cmd_q[i] = q;
            if self.gentle {
                // The board computes torque = kp (q - measured) - kd dq. Bound the first part at GENTLE_TAU.
                let (kp, near) = (j.kp.clamp(0.0, GENTLE_KP), GENTLE_TAU / GENTLE_KP);
                let q = q.clamp(st.motors[i].q - near, st.motors[i].q + near);
                cmd.motors[i] = MotorCmd { q, dq: 0.0, tau: 0.0, kp, kd: j.kd.clamp(0.0, 1.0) };
                continue;
            }
            cmd.motors[i] = MotorCmd {
                q,
                dq: j.dq.clamp(-RATE_MAX, RATE_MAX),
                tau: j.tau.clamp(-TAU_MAX[k], TAU_MAX[k]),
                kp: j.kp.clamp(0.0, KP_MAX),
                kd: j.kd.clamp(0.0, KD_MAX),
            };
        }
        cmd
    }
}

/// Request velocity damping. This cannot guarantee physical stopping or support.
pub fn brake() -> LowCmd {
    let mut c = LowCmd::default();
    for m in &mut c.motors {
        m.kd = KD_BRAKE;
    }
    c
}

#[cfg(test)]
mod tests {
    use super::*;
    use go1_proto::core::JointTarget;
    use go1_proto::low::{LowCmd, LowState, LOW_CMD_LEN};

    fn state(q: [f32; 3]) -> LowState {
        // Build a state through the wire format, as the loop gets it.
        let mut b = vec![0u8; 820];
        b[0] = 0xFE;
        b[1] = 0xEF;
        b[2] = 0xFF;
        b[22..26].copy_from_slice(&1f32.to_le_bytes());
        b[718] = 90;
        b[729..735].fill(128);
        for i in 0..JOINTS {
            let o = 75 + i * 32;
            b[o + 1..o + 5].copy_from_slice(&q[i % 3].to_le_bytes());
            b[o + 23] = 40;
        }
        LowState::decode(&b).unwrap()
    }
    fn targets(q: [f32; 3], kp: f32) -> Targets {
        let mut t = Targets::default();
        for (i, j) in t.joints.iter_mut().enumerate() {
            *j = JointTarget { q: q[i % 3], dq: 0.0, tau: 0.0, kp, kd: 1.0 };
        }
        t
    }
    const STAND: [f32; 3] = [0.0, 0.8, -1.6];

    #[test]
    fn reserve_and_low_charge_have_distinct_thresholds() {
        let mut st = state(STAND);
        let t = targets(STAND, 20.0);
        let mut s = Safety::new(500.0);
        st.battery.soc = 30;
        s.step(Some(&st), Some((&t, 0)));
        st.battery.soc = 26;
        s.step(Some(&st), Some((&t, 0)));
        assert_eq!(s.mode(), CoreMode::Active);
        st.battery.soc = 25;
        assert_eq!(s.step(Some(&st), Some((&t, 0))), brake());
        assert_eq!(s.fault(), Fault::Battery);
        for (soc, cell) in [(25, 4096), (29, 4096), (90, 0)] {
            let mut s = Safety::new(500.0);
            st.battery.soc = soc;
            st.battery.cell_mv[0] = cell;
            assert_eq!(s.step(Some(&st), None), LowCmd::default());
            assert_eq!(s.step(Some(&st), Some((&t, 0))), brake());
            assert_eq!(s.fault(), Fault::Battery);
        }
    }

    #[test]
    fn passive_until_a_target_comes() {
        let mut s = Safety::new(500.0);
        let c = s.step(Some(&state(STAND)), None);
        assert_eq!(c, LowCmd::default());
        assert_eq!(s.mode(), CoreMode::Passive);
        assert_eq!(c.encode().len(), LOW_CMD_LEN);
    }

    #[test]
    fn first_command_asks_for_no_jump_and_ramps() {
        let mut s = Safety::new(500.0);
        let st = state(STAND);
        let t = targets([0.5, 1.5, -2.2], 40.0);
        let c = s.step(Some(&st), Some((&t, 0)));
        // 1.5 rad/s soft start at 500 Hz = 0.003 rad per tick
        assert!((c.motors[1].q - 0.803).abs() < 1e-4, "{}", c.motors[1].q);
        let mut last = c;
        for _ in 0..2000 {
            last = s.step(Some(&st), Some((&t, 0)));
        }
        assert!((last.motors[1].q - 1.5).abs() < 1e-4 && (last.motors[2].q + 2.2).abs() < 1e-4);
    }

    #[test]
    fn clamps_position_gain_torque() {
        let mut s = Safety::new(500.0);
        let st = state(STAND);
        let mut t = targets([9.0, -9.0, 9.0], 9999.0);
        t.joints[2].tau = 500.0;
        let mut c = LowCmd::default();
        for _ in 0..5000 {
            c = s.step(Some(&st), Some((&t, 0)));
        }
        assert_eq!((c.motors[0].q, c.motors[1].q, c.motors[2].q), (Q_MAX[0], Q_MIN[1], Q_MAX[2]));
        assert_eq!((c.motors[0].kp, c.motors[2].tau), (KP_MAX, TAU_MAX[2]));
    }

    #[test]
    fn stale_target_latches_even_after_fresh_target() {
        let mut s = Safety::new(500.0);
        let st = state(STAND);
        let t = targets(STAND, 40.0);
        s.step(Some(&st), Some((&t, 0)));
        let c = s.step(Some(&st), Some((&t, TARGET_TIMEOUT_MS + 1)));
        assert_eq!((s.mode(), c.motors[5].kp, c.motors[5].kd), (CoreMode::Fault, 0.0, KD_BRAKE));
        s.step(Some(&st), Some((&t, 0)));
        assert_eq!(s.fault(), Fault::TargetLost);
    }

    #[test]
    fn invalid_measurements_latch() {
        let t = targets(STAND, 40.0);
        for case in 0..7 {
            let mut s = Safety::new(500.0);
            let mut st = state(STAND);
            match case {
                0 => st.quat = [0.; 4],
                1 => st.quat = [0., 1., 0., 0.],
                2 => st.rpy[1] = f32::NAN,
                3 => st.motors[7].q = f32::INFINITY,
                4 => st.battery.soc = 0,
                5 => st.gyro[0] = f32::NAN,
                _ => st = state([0.; 3]),
            }
            assert_eq!(s.step(Some(&st), Some((&t, 0))), brake());
            assert_eq!(s.step(Some(&state(STAND)), Some((&t, 0))), brake());
            assert_eq!(s.mode(), CoreMode::Fault);
        }
    }

    #[test]
    fn faults_latch() {
        let st = state(STAND);
        let t = targets(STAND, 40.0);
        let mut bad = t;
        bad.joints[3].q = f32::NAN;
        let mut s = Safety::new(500.0);
        let c = s.step(Some(&st), Some((&bad, 0)));
        assert_eq!((s.fault(), c), (Fault::BadTarget, brake()));
        assert_eq!(s.step(Some(&st), Some((&t, 0))), brake()); // a good target does not clear it

        let mut s = Safety::new(500.0);
        let mut tilted = state(STAND);
        tilted.rpy[0] = 0.85;
        s.step(Some(&tilted), Some((&t, 0)));
        assert_eq!(s.fault(), Fault::Tilt);

        let mut s = Safety::new(500.0);
        let mut hot = state(STAND);
        hot.motors[7].temperature = 85;
        s.step(Some(&hot), Some((&t, 0)));
        assert_eq!(s.fault(), Fault::Hot);

        let mut s = Safety::new(500.0);
        s.step(Some(&st), Some((&t, 0)));
        s.step(None, Some((&t, 0)));
        assert_eq!(s.fault(), Fault::StateLost);
    }

    #[test]
    fn one_try_to_get_up_after_a_fall() {
        let on_its_back = |s: &mut LowState| (s.quat, s.rpy) = ([0.0, 1.0, 0.0, 0.0], [3.1, 0.0, 0.0]);
        let t = targets([0.0, 1.2, -2.0], 25.0);
        let fallen = || {
            let (mut s, mut st) = (Safety::new(500.0), state([0.0, 1.2, -2.0]));
            assert!(!s.recover(&st), "only after a fall");
            s.step(Some(&st), Some((&t, 0)));
            on_its_back(&mut st);
            s.step(Some(&st), Some((&t, 0)));
            assert_eq!(s.fault(), Fault::Tilt);
            (s, st)
        };
        assert_eq!(Fault::Tilt as u8, go1_proto::core::TILT_FAULT);
        let (mut s, mut st) = fallen();
        st.gyro[0] = 2.0;
        assert!(!s.recover(&st), "still rolling");
        st.gyro[0] = 0.0;
        assert!(s.recover(&st));
        s.step(Some(&st), Some((&t, 0)));
        assert_eq!((s.mode(), s.rising()), (CoreMode::Active, true));
        // Upright again: the tilt limit returns.
        let good = state([0.0, 1.2, -2.0]);
        for _ in 0..200 { s.step(Some(&good), Some((&t, 0))); }
        assert!(!s.rising() && s.mode() == CoreMode::Active);
        s.step(Some(&st), Some((&t, 0)));
        assert_eq!(s.fault(), Fault::Tilt);
        // A try that does not succeed ends. Another fault can not be cleared.
        let (mut s, st) = fallen();
        assert!(s.recover(&st));
        for _ in 0..(RISE_LIMIT_S * 500.0) as usize + 5 { s.step(Some(&st), Some((&t, 0))); }
        assert_eq!(s.fault(), Fault::Tilt);
        let mut s = Safety::new(500.0);
        s.trip(Fault::Remote);
        assert!(!s.recover(&state([0.0, 1.2, -2.0])));
    }

    #[test]
    fn release_needs_a_folded_still_robot_and_allows_a_new_start() {
        let lying = state([0.0, 1.2, -2.7]);
        let t = targets([0.0, 1.2, -2.7], 40.0);
        let mut s = Safety::new(500.0);
        assert!(!s.release(&lying), "nothing to release");
        s.step(Some(&lying), Some((&t, 0)));
        assert!(!s.release(&state(STAND)), "a standing robot would drop");
        assert_eq!(s.mode(), CoreMode::Active);
        assert!(s.release(&lying));
        assert_eq!((s.step(Some(&lying), None), s.fault()), (LowCmd::default(), Fault::None));
        s.step(Some(&lying), Some((&t, 0)));
        assert_eq!(s.mode(), CoreMode::Active);
        s.trip(Fault::Remote);
        assert!(!s.release(&lying) && s.fault() == Fault::Remote, "a fault stays");
    }

    #[test]
    fn gentle_is_slow_and_weak_and_starts_with_hanging_legs() {
        let hanging = state([0.0, 0.3, -0.9]);
        assert!(!Safety::new(500.0).start_ok(&hanging));
        // Hips spread by a fall: yes. Inward or too far: no.
        for (hip, ok) in [(0.5, true), (0.75, true), (0.85, false), (-0.55, false)] {
            let mut lying = state([0.0, 1.15, -2.72]);
            for (i, m) in lying.motors.iter_mut().enumerate().filter(|(i, _)| i % 3 == 0) { m.q = if i / 3 % 2 == 1 { hip } else { -hip }; }
            assert_eq!(Safety::new(500.0).start_ok(&lying), ok, "hip {hip}");
        }
        let mut s = Safety::gentle(500.0);
        assert!(s.start_ok(&hanging));
        assert!(!s.start_ok(&state([0.0, 0.3, 0.5])), "a joint out of its range has a wrong zero");
        let mut t = targets([0.0, 1.5, -2.5], 40.0);
        t.joints[1].tau = 20.0;
        let mut c = s.step(Some(&hanging), Some((&t, 0)));
        assert!((c.motors[1].q - 0.301).abs() < 1e-4, "0.5 rad/s: {}", c.motors[1].q);
        let mut crossed = state([0.0, 0.3, -2.7]);
        crossed.motors[3].q = -0.67;
        let mut s = Safety::gentle(500.0);
        for _ in 0..500 { c = s.step(Some(&crossed), Some((&t, 0))); }
        assert!(c.motors[1].q == 0.3 && c.motors[5].q == -2.7 && c.motors[3].q > -0.67, "hips first");
        let mut s = Safety::gentle(500.0);
        // The leg is held fast: the torque stays small however long it takes.
        for _ in 0..5000 { c = s.step(Some(&hanging), Some((&t, 0))); }
        for (m, st) in c.motors.iter().zip(&hanging.motors) { assert!(m.kp * (m.q - st.q).abs() <= GENTLE_TAU + 1e-3 && m.tau == 0.0); }
    }

    #[test]
    fn fault_texts_match_the_faults() {
        use go1_proto::core::fault_text;
        assert_eq!(fault_text(Fault::None as u8), None);
        assert!(fault_text(Fault::Tilt as u8).unwrap().contains("tilted"));
        assert!(fault_text(Fault::Disarmed as u8).unwrap().contains("switched off"));
        assert!(fault_text(Fault::Remote as u8).unwrap().contains("remote"));
        assert_eq!(fault_text(Fault::Remote as u8 + 1), Some("Unknown fault"));
    }
}
