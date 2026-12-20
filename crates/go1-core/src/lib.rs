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
}

pub struct Limits {
    pub tilt_rad: f32,
    pub temp_c: i8,
    pub speed: f32,
}
impl Default for Limits {
    fn default() -> Self {
        Limits { tilt_rad: 1.0, temp_c: 80, speed: 40.0 }
    }
}

pub struct Safety {
    pub limits: Limits,
    dt: f32,
    mode: CoreMode,
    fault: Fault,
    cmd_q: [f32; JOINTS], // last commanded angle, the base of the rate limit
    active_s: f32,
}

impl Safety {
    pub fn new(hz: f32) -> Safety {
        Safety { limits: Limits::default(), dt: 1.0 / hz, mode: CoreMode::Passive, fault: Fault::None, cmd_q: [0.0; JOINTS], active_s: 0.0 }
    }
    pub fn mode(&self) -> CoreMode { self.mode }
    pub fn fault(&self) -> Fault { self.fault }

    fn trip(&mut self, f: Fault) -> LowCmd {
        self.fault = f;
        self.mode = CoreMode::Fault;
        brake()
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
        if st.rpy[0].abs() > self.limits.tilt_rad || st.rpy[1].abs() > self.limits.tilt_rad {
            return self.trip(Fault::Tilt);
        }
        for m in &st.motors {
            if m.temperature >= self.limits.temp_c {
                return self.trip(Fault::Hot);
            }
            if m.dq.abs() > self.limits.speed {
                return self.trip(Fault::Speed);
            }
        }
        let Some((t, _)) = targets.filter(|(_, age)| *age <= TARGET_TIMEOUT_MS) else {
            // No fresh target: brake after active driving, else stay limp.
            if self.mode == CoreMode::Active {
                self.mode = CoreMode::Damping;
            }
            return if self.mode == CoreMode::Damping { brake() } else { LowCmd::default() };
        };
        if t.joints.iter().any(|j| !(j.q.is_finite() && j.dq.is_finite() && j.tau.is_finite() && j.kp.is_finite() && j.kd.is_finite())) {
            return self.trip(Fault::BadTarget);
        }
        if self.mode != CoreMode::Active {
            // Start from where the joints are, so the first command asks for no jump.
            for (c, m) in self.cmd_q.iter_mut().zip(&st.motors) {
                *c = m.q;
            }
            self.active_s = 0.0;
            self.mode = CoreMode::Active;
        }
        self.active_s += self.dt;
        let rate = if self.active_s < SOFT_START_S { RATE_SOFT } else { RATE_MAX };
        let max_step = rate * self.dt;
        let mut cmd = LowCmd::default();
        for i in 0..JOINTS {
            let (k, j) = (i % 3, &t.joints[i]);
            let want = j.q.clamp(Q_MIN[k], Q_MAX[k]);
            let q = self.cmd_q[i] + (want - self.cmd_q[i]).clamp(-max_step, max_step);
            self.cmd_q[i] = q;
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

/// Velocity damping on all joints: the robot sinks slowly, it does not drop.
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
    fn stale_target_brakes_and_fresh_target_resumes() {
        let mut s = Safety::new(500.0);
        let st = state(STAND);
        let t = targets(STAND, 40.0);
        s.step(Some(&st), Some((&t, 0)));
        let c = s.step(Some(&st), Some((&t, TARGET_TIMEOUT_MS + 1)));
        assert_eq!((s.mode(), c.motors[5].kp, c.motors[5].kd), (CoreMode::Damping, 0.0, KD_BRAKE));
        s.step(Some(&st), Some((&t, 0)));
        assert_eq!(s.mode(), CoreMode::Active);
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
        tilted.rpy[0] = 1.2;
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
}
