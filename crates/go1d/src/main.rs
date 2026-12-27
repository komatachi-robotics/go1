//! go1d: control daemon for the Unitree Go1.
//!
//! One thread speaks the Unitree high-level UDP protocol at a fixed rate.
//! One thread serves a small HTTP API. All motion is bounded: speed limits,
//! a maximum duration, and an automatic stop when a move ends.
//! Hardware locked out. The original sport backend transmits IDLE even at startup.
//!
//! Backends (GO1_BACKEND): "sport" (default) drives Unitree's own controller over the high-level protocol;
//! "policy" drives `go1-policy serve` (learned policy through go1-core) at GO1_POLICY_ADDR (127.0.0.1:8011).
//! With the policy backend, /move takes "gait": "trot" | "pronk" | "pace" | "bound".

use go1_nav::dock::{self, Dock};
use go1_nav::plan::{Planner, View, Way};
use go1_nav::route::{Point, Route, Step, Trail};
use go1_proto::policy::{Action, Phase, PolicyCmd, PolicyStatus, GAIT_NAMES, TRICKS};
use go1_proto::{HighCmd, HighState, Mode};
use serde_json::{json, Value};
mod hand;
mod marker;

use hand::{Hand, Order};
use std::collections::VecDeque;
use std::io::{Read, Write};
use std::net::{TcpStream, UdpSocket};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// Default speed limits. GO1_MAX_VX / GO1_MAX_VY / GO1_MAX_YAW raise them, never past the hard caps.
const MAX_VX: f32 = 0.5;
const MAX_VY: f32 = 0.25;
const MAX_YAW: f32 = 0.8;
const CAP_VX: f32 = 2.0;
/// Highest speed by hand while the cameras are silent, m/s.
const CREEP: f32 = 0.2;
const CAP_VY: f32 = 0.6;
const CAP_YAW: f32 = 2.5;
const MAX_DURATION: f32 = 4.0;
/// Foot lift and body height ranges, relative to Unitree's defaults.
const FOOT_RAISE: (f32, f32) = (-0.04, 0.05);
const BODY_HEIGHT: (f32, f32) = (-0.12, 0.04);
/// Gaits: 1 trot, 2 fast trot, 3 stairs (high steps), 4 obstacle trot.
const GAITS: [u8; 4] = [1, 2, 3, 4];
const LOOP_HZ: u64 = 200;
/// The control page, for a browser. Other clients get JSON from the same address.
const PAGE: &str = include_str!("page.html");

/// Trained range of the jump policy, m. Equal to JUMP_HEIGHT and JUMP_LENGTH in go1-policy.
const JUMP_HEIGHT: (f32, f32) = (0.06, 0.30);
const JUMP_LENGTH: (f32, f32) = (0.0, 0.90);

#[derive(Clone, Copy, PartialEq)]
enum Goal {
    Passive,                    // legacy sport backend transmits IDLE, not receive-only
    Stand,                      // stand up and hold
    /// `careful`: with the obstacle stop.
    Move { cmd: HighCmd, until: Instant, careful: bool },
    Trick { which: u8, until: Instant }, // policy backend: one of go1_proto::policy::TRICKS
    Jump { height: f32, length: f32, until: Instant }, // policy backend: asked for until `until`, then stand
    Mission,                    // policy backend: follow Shared::route
    GetUp { until: Instant }, // policy backend, after a fall: asked for until `until`, then stand
    LieDown { since: Instant }, // stand down, then motors off (damping)
}

struct Shared {
    goal: Goal,
    state: Option<HighState>,
    policy: Option<PolicyStatus>,
    last_rx: Option<Instant>,
    route: Option<Route>,
    trail: Trail,
    /// The marker at the end of the mission, if one was ordered.
    dock: Option<Dock>,
    /// What the last mission does or how it ended.
    mission: &'static str,
    sight: Sight,
    /// A camera looks for markers.
    marker_eye: bool,
    /// Last request of the driver.
    heard: Instant,
}

/// What the cameras say about the way. `at` None: no camera points ever came.
#[derive(Default)]
struct Sight {
    at: Option<Instant>,
    via: Option<Point>,
    blocked: Option<Instant>,
    /// Steps, edges and holes around the robot, for driving by hand.
    walls: Vec<Point>,
    /// Ground seen ahead, m of travel, and where and at which heading that was.
    seen: (f32, Point, f32),
    /// Way left to the next of them in the direction of travel, m, and the part of the ordered speed that is safe.
    free: Option<f32>,
    brake: f32,
    /// Position and attitude of the last second: a picture is older than the state.
    past: VecDeque<(Instant, [f32; 3], [f32; 3])>,
    /// The height map for GET /map: x and y of the corner, m, then one byte per cell (HeightMap::encode_u8).
    map: Vec<u8>,
}

impl Sight {
    /// Position and attitude at that time, as near as is known. None: no state yet.
    fn pose(&self, when: Instant) -> Option<([f32; 3], [f32; 3])> {
        self.past.iter().min_by_key(|q| if q.0 > when { q.0 - when } else { when - q.0 }).map(|q| (q.1, q.2))
    }
}

/// Under go1-start only: end this program, and go1-start starts all three again with free motors.
/// By itself when a stop came before the robot ever stood up: it was carried or tilted, nothing can fall.
/// After any other stop a person decides (L2 + Start, POST /restart): the braked legs may still hold the robot.
#[derive(Default)]
struct Restart { stood: bool, stopped: Option<Instant> }

fn service() -> bool { std::env::var_os("GO1_SERVICE").is_some() }

/// Runs without motor permission (go1@watch). An order that reaches go1-core then is a fault: it brakes the motors, and their
/// 3 kHz noise is 16 dB louder at the microphone. So such orders are refused here.
fn locked(mode: Option<&str>) -> bool { mode == Some("watch") }
fn motors_locked() -> bool { locked(std::env::var("GO1_MODE").ok().as_deref()) }
const LOCKED: &str = "the motors are locked: this robot runs without motor permission. The owner gives it at the computer, not by voice";
fn needs_motors(url: &str) -> bool { matches!(url, "/stand" | "/lie_down" | "/move" | "/jump" | "/trick" | "/get_up" | "/goto" | "/return") }

fn restart(why: &str) -> ! {
    eprintln!("go1d: start again: {why}");
    std::process::exit(3)
}

impl Restart {
    fn due(&mut self, phase: Phase, soc: u8, now: Instant) -> bool {
        if phase != Phase::Stopped {
            self.stood |= phase != Phase::Passive;
            self.stopped = None;
            return false;
        }
        // Nor for an empty battery: that would start and stop again until it is dead.
        !self.stood && !go1_proto::core::battery_empty(soc) && now - *self.stopped.get_or_insert(now) > Duration::from_secs(2)
    }
}

/// Orders of the handheld remote, as if they came from the page. `limits`: vx, vy, yaw.
fn hand_step(s: &mut Shared, hand: &mut Hand, limits: [f32; 3]) {
    let fresh = s.last_rx.is_some_and(|t| t.elapsed() < Duration::from_millis(200));
    let Some(p) = s.policy else { return };
    let Some(order) = hand.step(p.remote.filter(|_| fresh), p.phase) else { return };
    if order == Order::Restart {
        if service() { restart("remote"); }
        return;
    }
    if motors_locked() { return; }
    let now = Instant::now();
    if order != Order::Return && s.goal == Goal::Mission { (s.route, s.mission) = (None, "cancelled"); }
    s.goal = match order {
        // Standing up, lying down and jumping go to their end.
        Order::Drive(..) | Order::Halt if !matches!(s.goal, Goal::Stand | Goal::Move { .. } | Goal::Mission) => return,
        Order::Drive(d, careful) => Goal::Move {
            cmd: HighCmd { mode: Mode::VelWalk, gait: 0, vx: d[0] * limits[0], vy: d[1] * limits[1], yaw_speed: d[2] * limits[2], foot_raise: 0., body_height: 0. },
            until: now + Duration::from_millis(200), careful,
        },
        Order::Halt | Order::Stand => Goal::Stand,
        Order::LieDown => Goal::LieDown { since: now },
        Order::GetUp if p.core_fault == go1_proto::core::TILT_FAULT => Goal::GetUp { until: now + Duration::from_secs(2) },
        Order::Jump if s.goal == Goal::Stand => Goal::Jump { height: 0.1, length: 0., until: now + Duration::from_millis(200) },
        Order::Return => { let _ = start_mission(s, &json!({}), true, limits[0], limits[2]); return; }
        Order::GetUp | Order::Jump | Order::Restart => return,
    };
}

/// GO1_LEASH, s: the driver is far away and must be heard this often. Silent: stop walking, 1.5 s later lie down softly.
/// A driver asks for the state many times per second, so nothing more is needed on the other side.
fn leash_step(s: &mut Shared, leash: Duration) {
    let (quiet, Some(p)) = (s.heard.elapsed(), s.policy) else { return };
    if quiet < leash { return; }
    match p.phase {
        Phase::Walking if s.goal != Goal::Stand => {
            if s.goal == Goal::Mission { (s.route, s.mission) = (None, "driver lost"); }
            s.goal = Goal::Stand;
            eprintln!("go1d: driver lost, stop");
        }
        Phase::Standing if s.goal == Goal::Mission => (s.route, s.mission, s.goal) = (None, "driver lost", Goal::Stand),
        Phase::Standing if s.goal == Goal::Stand && quiet > leash + Duration::from_millis(1500) => {
            s.goal = Goal::LieDown { since: Instant::now() };
            eprintln!("go1d: driver lost, lie down");
        }
        _ => {}
    }
}

/// The obstacle stop for driving by hand: slower near an obstacle, stop before it. Also when the driver still pushes.
/// Turning is always free. Without fresh pictures the robot only creeps.
fn brake(s: &mut Shared) {
    s.sight.free = None;
    let (Goal::Move { cmd, careful: true, .. }, Some(p), Some(at)) = (s.goal, s.policy, s.sight.at) else { return };
    let speed = cmd.vx.hypot(cmd.vy);
    if speed < 1e-3 { return; }
    let limit = if at.elapsed() > Duration::from_millis(600) { CREEP } else {
        let mut free = go1_nav::plan::free(&s.sight.walls, [p.position[0], p.position[1]], p.rpy[2], [cmd.vx, cmd.vy]);
        // Forward: only as fast as it can stop on ground it has seen. The other cameras do not see far enough for this.
        if cmd.vx > cmd.vy.abs() {
            let (seen, from, yaw) = s.sight.seen;
            let gone = (p.position[0] - from[0]) * yaw.cos() + (p.position[1] - from[1]) * yaw.sin();
            free = free.min((seen - gone).max(0.));
        }
        if free < 1. { s.sight.free = Some(free); }
        go1_nav::plan::safe_speed(free)
    };
    let k = (limit / speed).min(1.);
    s.sight.brake = k;
}

/// One 50 Hz step of the mission: speed forward and left, and turn. Ends it when the robot arrives or cannot go on.
/// None: stand still on all feet.
fn mission_step(s: &mut Shared) -> Option<[f32; 3]> {
    let fresh = s.last_rx.is_some_and(|t| t.elapsed() < Duration::from_millis(200));
    let Some(p) = s.policy.filter(|_| fresh) else { return Some([0.0; 3]) };
    let here = [p.position[0], p.position[1]];
    if matches!(p.phase, Phase::Standing | Phase::Walking) { s.trail.add(here, p.rpy[2]); }
    if s.goal != Goal::Mission { return Some([0.0; 3]); }
    if matches!(p.phase, Phase::Standing | Phase::Walking | Phase::StandingUp) && s.dock.as_mut().is_some_and(|d| d.settling(0.02)) { return None; }
    // With cameras: only walk on a planned way. Wait while there is none; end the mission if that lasts.
    let sees = s.sight.at.map(|t| t.elapsed());
    let end = match (p.phase, s.route.as_mut()) {
        (Phase::Standing | Phase::Walking, Some(_)) if sees.is_some_and(|t| t > Duration::from_millis(600)) => {
            if sees.unwrap() < Duration::from_secs(5) { return Some([0.0; 3]); }
            "blind"
        }
        (Phase::Standing | Phase::Walking, Some(_)) if sees.is_some() && s.sight.via.is_none() => {
            if s.sight.blocked.is_none_or(|t| t.elapsed() < Duration::from_secs(5)) { return Some([0.0; 3]); }
            "blocked"
        }
        (Phase::Standing | Phase::Walking, Some(route)) => {
            let near = s.dock.as_mut().filter(|_| route.on_last()).map_or(dock::Step::Far, |d| {
                if let Some(to) = d.place() { route.end_at([to[0], to[1]]); }
                d.step(here, p.rpy[2], |way| go1_nav::plan::free(&s.sight.walls, here, p.rpy[2], way), 0.02)
            });
            match near {
                dock::Step::Go(v) => return Some(v),
                dock::Step::Stand => return None,
                dock::Step::Arrived => "arrived",
                dock::Step::Missed => "stuck",
                dock::Step::Far => match route.step(here, p.rpy[2], s.sight.via, 0.02) {
                    Step::Go(v) => return Some(v),
                    Step::Arrived if s.dock.as_mut().is_some_and(|d| d.look_around(p.rpy[2])) => return Some([0.; 3]),
                    Step::Arrived => "arrived",
                    Step::Stuck => "stuck",
                },
            }
        }
        (Phase::StandingUp, Some(_)) => return Some([0.0; 3]),
        _ => "stopped",
    };
    (s.goal, s.route, s.mission) = (Goal::Stand, None, end);
    Some([0.0; 3])
}

/// Camera points to a height map around the robot, and 10 times per second what is in the way, and a way for the mission.
fn sight_loop(shared: Arc<Mutex<Shared>>, listen: String, step: f32, delay: Duration) {
    use go1_proto::points;
    let sock = UdpSocket::bind(&listen).unwrap_or_else(|e| panic!("bind {listen}: {e}"));
    const SIDE: usize = 240; // 12 m: remembers a dead end
    let mut map = go1_terrain::ground::GroundMap::new(SIDE, 0.05);
    let (mut planner, mut buf) = (Planner::new(step), [0u8; points::MAX_LEN + 1]);
    let mut cells = Vec::new();
    // One entry per camera: their errors differ, so each picture goes into the map by itself.
    let mut pictures: Vec<(std::net::SocketAddr, Vec<[f32; 3]>)> = Vec::new();
    // Height of the odometry above the height in the map: its drift.
    let mut drift = 0f32;
    let mut stood = false;
    let mut due = Instant::now();
    loop {
        // One picture is many packets, close together. Take them all: the height error needs a wide view. With five
        // cameras there is hardly a pause: 25 ms is enough.
        pictures.iter_mut().for_each(|p| p.1.clear());
        let mut got = None;
        sock.set_read_timeout(Some(Duration::from_millis(100))).unwrap();
        let mut began = None;
        while let Ok((n, from)) = sock.recv_from(&mut buf) {
            let k = pictures.iter().position(|p| p.0 == from).unwrap_or_else(|| {
                if pictures.len() >= 16 { pictures.clear(); } // cameras that started again
                pictures.push((from, Vec::new()));
                pictures.len() - 1
            });
            got = points::decode(&buf[..n], &mut pictures[k].1).or(got);
            if began.get_or_insert_with(Instant::now).elapsed() > Duration::from_millis(25) { break; }
            sock.set_read_timeout(Some(Duration::from_millis(8))).unwrap();
        }
        let (p, taken, target) = {
            let mut s = shared.lock().unwrap();
            if got.is_some() { s.sight.at = Some(Instant::now()); }
            let Some(p) = s.policy else { continue };
            let taken = s.sight.pose(Instant::now() - delay).unwrap_or((p.position, p.rpy));
            (p, taken, s.route.as_ref().map(|r| r.target([p.position[0], p.position[1]])))
        };
        // A robot that does not stand sees its own legs, and its odometry is not valid: show the map, but forget it.
        // From walking to standing still it passes through StandingUp: it stays on its feet, so the map stays.
        let stands = matches!(p.phase, Phase::Standing | Phase::Walking) || stood && p.phase == Phase::StandingUp;
        if stands != stood {
            (stood, drift) = (stands, 0.);
            map.clear();
            planner = Planner::new(step);
        }
        if got.is_some() {
            map.recenter(p.position[0], p.position[1]);
            let (at, rpy) = taken;
            let pose = |drift: f32| go1_terrain::Pose::from_xyz_rpy([at[0], at[1], at[2] - drift], rpy[0], rpy[1], rpy[2]);
            // The camera with the most points on known ground shows the drift. In full: a part left over makes a step.
            if let Some(e) = pictures.iter().max_by_key(|p| p.1.len()).and_then(|p| map.height_error(&p.1, &pose(drift), 40)) { drift += e; }
            for p in pictures.iter().filter(|p| !p.1.is_empty()) { map.insert(&p.1, &pose(drift)); }
        }
        if Instant::now() < due { continue; }
        due = Instant::now() + Duration::from_millis(100);
        let corner = |v: f32| (((v / 0.05).floor() as i32 - SIDE as i32 / 2) as f32 * 0.05).to_le_bytes();
        let mut picture = Vec::with_capacity(8 + SIDE * SIDE);
        map.encode_u8(p.position[2] - drift, &mut cells);
        for b in [&corner(p.position[0])[..], &corner(p.position[1]), &cells] { picture.extend_from_slice(b); }
        shared.lock().unwrap().sight.map = picture;
        if !stands { shared.lock().unwrap().sight.walls.clear(); continue; }
        let view = View { side: SIDE, cell: 0.05, ground: &|x, y| map.at(x, y) };
        let here = [p.position[0], p.position[1]];
        let mut walls = planner.survey(&view, here, p.rpy[2]);
        walls.retain(|w| (w[0] - here[0]).hypot(w[1] - here[1]) < 3.);
        let seen = go1_nav::plan::seen(&|x, y| map.at(x, y).is_some(), here, p.rpy[2]);
        {
            let mut s = shared.lock().unwrap();
            (s.sight.walls, s.sight.seen) = (walls, (seen, here, p.rpy[2]));
        }
        let Some((goal, near)) = target else {
            let mut s = shared.lock().unwrap();
            (s.sight.via, s.sight.blocked) = (None, None);
            continue;
        };
        let way = planner.plan(&view, here, goal, near);
        let mut s = shared.lock().unwrap();
        match way {
            Way::To(to) => (s.sight.via, s.sight.blocked) = (Some(to), None),
            Way::None => { s.sight.via = None; s.sight.blocked.get_or_insert(Instant::now()); }
        }
    }
}

/// Policy backend: 50 Hz PolicyCmd to go1-policy serve, PolicyStatus back.
fn policy_loop(shared: Arc<Mutex<Shared>>, addr: String, limits: [f32; 3]) {
    // Lift of the feet, m. 0.04 steps softly on a floor; broken ground needs 0.08.
    let lift = env("GO1_LIFT", "0.08").parse::<f32>().ok().filter(|v| (0.03..=0.1).contains(v)).expect("GO1_LIFT must be 0.03 to 0.1");
    let leash = Some(env("GO1_LEASH", "0").parse::<f32>().ok().filter(|v| *v == 0. || (0.5..=60.).contains(v)).expect("GO1_LEASH must be 0 (off) or 0.5 to 60 s"))
        .filter(|v| *v > 0.).map(Duration::from_secs_f32);
    let (mut hand, mut again) = (Hand::default(), Restart::default());
    let sock = UdpSocket::bind("0.0.0.0:0").expect("bind UDP");
    sock.connect(&addr).expect("connect policy server");
    sock.set_nonblocking(true).expect("nonblocking");
    let mut buf = [0u8; 256];
    let mut seq = 0u32;
    let mut next = Instant::now();
    loop {
        let cmd = {
            let mut s = shared.lock().unwrap();
            if let Goal::Move { until, .. } | Goal::Jump { until, .. } | Goal::Trick { until, .. } | Goal::GetUp { until } = s.goal {
                if Instant::now() >= until { s.goal = Goal::Stand; }
            }
            seq += 1;
            hand_step(&mut s, &mut hand, limits);
            if let Some(t) = leash { leash_step(&mut s, t); }
            if service() && s.policy.is_some_and(|p| again.due(p.phase, p.soc, Instant::now())) { restart("stopped before it stood up"); }
            let mission = mission_step(&mut s);
            s.sight.brake = 1.;
            brake(&mut s);
            let safe = s.sight.brake;
            match s.goal {
                Goal::Passive => PolicyCmd { seq, action: Action::Passive, ..Default::default() },
                Goal::Stand => PolicyCmd { seq, action: Action::Stand, ..Default::default() },
                Goal::Jump { height, length, .. } => PolicyCmd { seq, action: Action::Jump, vx: length, height, ..Default::default() },
                Goal::Trick { which, .. } => PolicyCmd { seq, action: Action::Trick, gait: which, ..Default::default() },
                Goal::Mission => match mission {
                    Some([vx, vy, yaw]) => PolicyCmd { seq, action: Action::Walk, vx, vy, yaw, foot: lift, ..Default::default() },
                    None => PolicyCmd { seq, action: Action::Stand, ..Default::default() },
                },
                Goal::GetUp { .. } => PolicyCmd { seq, action: Action::GetUp, ..Default::default() },
                Goal::LieDown { .. } => PolicyCmd { seq, action: Action::LieDown, ..Default::default() },
                Goal::Move { cmd, .. } => PolicyCmd {
                    seq, action: Action::Walk, gait: cmd.gait, vx: cmd.vx * safe, vy: cmd.vy * safe, yaw: cmd.yaw_speed,
                    freq: 0.0, foot: lift + cmd.foot_raise, height: cmd.body_height,
                },
            }
        };
        let _ = sock.send(&cmd.encode());
        while let Ok(n) = sock.recv(&mut buf) {
            if let Some(st) = PolicyStatus::decode(&buf[..n]) {
                let mut s = shared.lock().unwrap();
                s.policy = Some(st);
                let now = Instant::now();
                s.last_rx = Some(now);
                s.sight.past.push_back((now, st.position, st.rpy));
                while s.sight.past.front().is_some_and(|p| now - p.0 > Duration::from_secs(1)) { s.sight.past.pop_front(); }
            }
        }
        next += Duration::from_millis(20);
        let now = Instant::now();
        if next > now { std::thread::sleep(next - now); } else { next = now; }
    }
}

fn env(name: &str, default: &str) -> String {
    std::env::var(name).unwrap_or_else(|_| default.to_string())
}

fn control_loop(shared: Arc<Mutex<Shared>>, robot: String) {
    let sock = UdpSocket::bind("0.0.0.0:0").expect("bind UDP");
    sock.set_nonblocking(true).expect("nonblocking");
    let period = Duration::from_micros(1_000_000 / LOOP_HZ);
    let mut buf = [0u8; 2048];
    let mut next = Instant::now();
    loop {
        let cmd = {
            let mut s = shared.lock().unwrap();
            let now = Instant::now();
            if let Goal::Move { until, .. } = s.goal {
                if now >= until {
                    s.goal = Goal::Stand;
                }
            }
            match s.goal {
                Goal::Passive => HighCmd::IDLE,
                // Zero-velocity walk mode: the robot stands still and is ready to walk.
                Goal::Stand if s.state.as_ref().map_or(false, |st| st.mode == Mode::VelWalk as u8 || st.mode == Mode::StandUp as u8 || st.mode == Mode::ForceStand as u8) =>
                    HighCmd { mode: Mode::VelWalk, gait: 1, ..HighCmd::IDLE },
                Goal::Stand | Goal::Jump { .. } | Goal::Trick { .. } | Goal::GetUp { .. } | Goal::Mission => HighCmd { mode: Mode::StandUp, gait: 1, ..HighCmd::IDLE },
                Goal::Move { cmd, .. } => cmd,
                Goal::LieDown { since } if now.duration_since(since) < Duration::from_secs(3) =>
                    HighCmd { mode: Mode::StandDown, gait: 0, ..HighCmd::IDLE },
                Goal::LieDown { .. } => HighCmd { mode: Mode::Damping, gait: 0, ..HighCmd::IDLE },
            }
        };
        let _ = sock.send_to(&cmd.encode(), &robot);
        while let Ok((n, _)) = sock.recv_from(&mut buf) {
            if let Some(st) = HighState::decode(&buf[..n]) {
                let mut s = shared.lock().unwrap();
                s.state = Some(st);
                s.last_rx = Some(Instant::now());
            }
        }
        next += period;
        let now = Instant::now();
        if next > now {
            std::thread::sleep(next - now);
        } else {
            next = now;
        }
    }
}

/// Simulation: no robot. The state follows the commands with simple kinematics.
/// For tests of the API and of clients such as go1-body.
fn sim_loop(shared: Arc<Mutex<Shared>>) {
    let dt = 1.0 / LOOP_HZ as f32;
    let mut st = HighState { soc: 100, mode: Mode::Damping as u8, body_height: 0.05, motors: vec![Default::default(); 12], ..Default::default() };
    loop {
        {
            let mut s = shared.lock().unwrap();
            let now = Instant::now();
            if let Goal::Move { until, .. } = s.goal {
                if now >= until {
                    s.goal = Goal::Stand;
                }
            }
            let (mode, vx, vy, yaw) = match s.goal {
                Goal::Passive => (st.mode, 0.0, 0.0, 0.0),
                Goal::Stand | Goal::Jump { .. } | Goal::Trick { .. } | Goal::GetUp { .. } | Goal::Mission => (Mode::VelWalk as u8, 0.0, 0.0, 0.0),
                Goal::Move { cmd, .. } => (Mode::VelWalk as u8, cmd.vx, cmd.vy, cmd.yaw_speed),
                Goal::LieDown { since } if now.duration_since(since) < Duration::from_secs(3) => (Mode::StandDown as u8, 0.0, 0.0, 0.0),
                Goal::LieDown { .. } => (Mode::Damping as u8, 0.0, 0.0, 0.0),
            };
            st.mode = mode;
            let target_h = if mode == Mode::VelWalk as u8 { 0.28 } else { 0.05 };
            st.body_height += (target_h - st.body_height) * (2.0 * dt);
            let (sin, cos) = st.rpy[2].sin_cos();
            st.position[0] += (vx * cos - vy * sin) * dt;
            st.position[1] += (vx * sin + vy * cos) * dt;
            st.rpy[2] += yaw * dt;
            st.velocity = [vx, vy, 0.0];
            st.yaw_speed = yaw;
            st.range_obstacle = [2.0; 4];
            s.state = Some(st.clone());
            s.last_rx = Some(now);
        }
        std::thread::sleep(Duration::from_micros(1_000_000 / LOOP_HZ));
    }
}

fn r3(v: f32) -> f64 {
    ((v as f64) * 1000.0).round() / 1000.0
}

const LEGS: [&str; 4] = ["front right", "front left", "rear right", "rear left"];

fn state_json(s: &Shared) -> Value {
    let goal = match s.goal {
        Goal::Passive => "passive",
        Goal::Stand => "stand",
        Goal::Move { .. } => "move",
        Goal::Jump { .. } => "jump",
        Goal::Trick { .. } => "trick",
        Goal::GetUp { .. } => "get_up",
        Goal::Mission => "mission",
        Goal::LieDown { .. } => "lie_down",
    };
    let connected = s.last_rx.map_or(false, |t| t.elapsed() < Duration::from_secs(1));
    let mut v = json!({ "connected": connected, "goal": goal, "standing": matches!(s.goal, Goal::Stand | Goal::Move { .. }) });
    if let Some(p) = &s.policy {
        v["backend"] = json!("policy");
        v["phase"] = json!(p.phase.name());
        v["standing"] = json!(connected && matches!(p.phase, Phase::Standing | Phase::Walking));
        v["core_fault"] = json!(p.core_fault);
        v["can_get_up"] = json!(connected && p.phase == Phase::Stopped && p.core_fault == go1_proto::core::TILT_FAULT);
        v["fault"] = if p.phase == Phase::Stopped && go1_proto::core::battery_empty(p.soc) { json!("The battery is too low, charge it") } else { json!(go1_proto::core::fault_text(p.core_fault)) };
        v["battery"] = json!({ "percent": p.soc });
        v["joints"] = json!(p.joints.map(r3));
        // Each leg: how far the knee is bent, the highest torque of its motors, and the raw value of its foot sensor.
        v["legs"] = json!((0..4).map(|i| json!({ "name": LEGS[i], "knee_deg": (-p.joints[i * 3 + 2]).to_degrees().round(),
            "load_nm": r3(p.torque[i * 3..i * 3 + 3].iter().fold(0., |m, t| m.max(t.abs()))), "foot": p.feet[i] })).collect::<Vec<_>>());
        v["hottest_motor_c"] = json!(p.hottest);
        if connected && p.phase == Phase::Passive {
            v["before_start"] = json!((0..4).filter_map(|i| go1_proto::core::unfolded(i, [p.joints[i * 3], p.joints[i * 3 + 1], p.joints[i * 3 + 2]])).collect::<Vec<_>>());
        }
        v["motors_allowed"] = json!(!motors_locked());
        v["pose"] = json!({ "roll_deg": r3(p.rpy[0].to_degrees()), "pitch_deg": r3(p.rpy[1].to_degrees()), "yaw_deg": r3(p.rpy[2].to_degrees()),
            "x": r3(p.position[0]), "y": r3(p.position[1]), "z": r3(p.position[2]) });
        v["velocity"] = json!({ "x": r3(p.velocity[0]), "y": r3(p.velocity[1]) });
        v["mission"] = json!({ "state": s.mission, "left_m": s.route.as_ref().map(|r| r3(r.left([p.position[0], p.position[1]]))), "way_back_m": r3(s.trail.length()),
            // The marker of the station: its number, and where the robot should stand: x, y and heading, once it is sure.
            "marker": s.dock.as_ref().map(|d| json!({ "id": d.id, "place": d.place().map(|p| [r3(p[0]), r3(p[1]), r3(p[2].to_degrees())]) })),
            "to": s.sight.via.map(|p| p.map(r3)), "blocked": s.sight.blocked.is_some(),
            "obstacle_m": s.sight.free.map(r3),
            "sees": s.sight.at.is_some_and(|t| t.elapsed() < Duration::from_secs(1)) });
        v["remote"] = json!(p.remote.is_some());
        v["imu"] = json!({ "gyro": p.gyro.map(r3), "accel": p.accel.map(r3) });
        return v;
    }
    if let Some(st) = &s.state {
        v["mode"] = json!(st.mode);
        v["battery"] = json!({ "percent": st.soc, "current_mA": st.current_ma, "cycles": st.cycles,
            "volts": r3(st.cell_mv.iter().map(|&c| c as f32).sum::<f32>() / 1000.0) });
        v["pose"] = json!({ "x": r3(st.position[0]), "y": r3(st.position[1]), "height": r3(st.body_height),
            "roll_deg": r3(st.rpy[0].to_degrees()), "pitch_deg": r3(st.rpy[1].to_degrees()), "yaw_deg": r3(st.rpy[2].to_degrees()) });
        v["velocity"] = json!({ "vx": r3(st.velocity[0]), "vy": r3(st.velocity[1]), "yaw_rate": r3(st.yaw_speed) });
        v["imu"] = json!({ "gyro": st.gyro.iter().map(|&x| r3(x)).collect::<Vec<_>>(), "accel": st.accel.iter().map(|&x| r3(x)).collect::<Vec<_>>() });
        v["gait"] = json!(st.gait);
        v["range_obstacle_m"] = json!(st.range_obstacle.iter().map(|&x| r3(x)).collect::<Vec<_>>());
        v["foot_force"] = json!(st.foot_force);
        v["joints"] = json!(st.motors.iter().map(|m| json!({ "q": r3(m.q), "dq": r3(m.dq), "tau": r3(m.tau), "temp_c": m.temperature })).collect::<Vec<_>>());
    }
    v
}

/// Tell the face lights (go1-face) what the robot does, five times per second. Silence there means: no controller.
fn face_loop(shared: Arc<Mutex<Shared>>, sock: Arc<UdpSocket>) {
    loop {
        std::thread::sleep(Duration::from_millis(200));
        let text = {
            let s = shared.lock().unwrap();
            let live = s.last_rx.is_some_and(|t| t.elapsed() < Duration::from_secs(1));
            s.policy.as_ref().filter(|_| live).map(|p| format!("state {} {}", p.phase.name(), p.soc.min(100)))
        };
        if let Some(t) = text { let _ = sock.send(t.as_bytes()); }
    }
}

/// POST /light {"color": "auto" | "off" | "rrggbb" | [12 of them]} as a command for go1-face.
fn light_command(body: &Value) -> Option<String> {
    let hex = |v: &Value| v.as_str().map(|s| s.trim_start_matches('#').to_lowercase()).filter(|s| s.len() == 6 && s.bytes().all(|b| b.is_ascii_hexdigit()));
    let c = match body.get("color")? {
        Value::Array(a) if a.len() == 12 => a.iter().map(hex).collect::<Option<Vec<_>>>()?.join(","),
        Value::String(s) if s == "auto" || s == "off" => s.clone(),
        v => hex(v)?,
    };
    Some(format!("light {c}"))
}

/// Minimal HTTP/1.0 GET for the camera agents on the robot's internal network.
fn http_get(url: &str) -> Result<Vec<u8>, String> {
    let rest = url.strip_prefix("http://").ok_or("only http:// is supported")?;
    let (host, path) = rest.split_once('/').map(|(h, p)| (h, format!("/{p}"))).unwrap_or((rest, "/".into()));
    let addr = host.parse::<std::net::SocketAddr>().map_err(|e| e.to_string())?;
    let mut s = TcpStream::connect_timeout(&addr, Duration::from_secs(3)).map_err(|e| e.to_string())?;
    s.set_read_timeout(Some(Duration::from_secs(5))).ok();
    write!(s, "GET {path} HTTP/1.0\r\nHost: {host}\r\n\r\n").map_err(|e| e.to_string())?;
    let mut buf = Vec::new();
    s.read_to_end(&mut buf).map_err(|e| e.to_string())?;
    let split = buf.windows(4).position(|w| w == b"\r\n\r\n").ok_or("bad response")?;
    if !buf.starts_with(b"HTTP/1.0 200") && !buf.starts_with(b"HTTP/1.1 200") {
        return Err("camera agent returned an error".into());
    }
    Ok(buf[split + 4..].to_vec())
}

fn num(body: &Value, key: &str, default: f32) -> Result<f32, String> {
    match body.get(key) {
        None => Ok(default),
        Some(v) => v.as_f64().map(|x| x as f32).filter(|x| x.is_finite()).ok_or(format!("{key} must be a number")),
    }
}

/// POST /goto {"x", "y"} or {"points": [[x, y], ...]}, and /return: back along the way the robot came,
/// and turned as it was at the start.
/// "marker": number of the marker near the last point. "search": true: look around there if it was not seen on the way.
/// Metres in the frame of the start pose. The mission runs here on the robot: it does not need the caller any more.
fn start_mission(s: &mut Shared, body: &Value, back: bool, max_vx: f32, max_yaw: f32) -> Result<f32, (u16, &'static str)> {
    let bad = |_| (400, "values must be numbers");
    let p = s.policy.ok_or((400, "a mission needs GO1_BACKEND=policy"))?;
    if !matches!(s.goal, Goal::Stand | Goal::Mission) || !matches!(p.phase, Phase::Standing | Phase::Walking) {
        return Err((409, "the robot must stand; POST /stand and wait until state.phase is standing"));
    }
    let speed = num(body, "speed", 0.5).map_err(bad)?;
    if !(0.2..=max_vx).contains(&speed) { return Err((400, "speed must be 0.2 m/s to the speed limit")); }
    let here = [p.position[0], p.position[1]];
    let points: Vec<Point> = if back { s.trail.back() } else if let Some(list) = body.get("points") {
        let xy = |v: &Value| Some([v.get(0)?.as_f64()? as f32, v.get(1)?.as_f64()? as f32]);
        list.as_array().and_then(|a| a.iter().map(xy).collect()).ok_or((400, "points must be [[x, y], ...]"))?
    } else {
        if body.get("x").is_none() || body.get("y").is_none() { return Err((400, "goto needs x and y, or points")); }
        vec![[num(body, "x", 0.0).map_err(bad)?, num(body, "y", 0.0).map_err(bad)?]]
    };
    let end = points.last().copied().unwrap_or(here);
    let mut route = Route::new(points, back, speed, max_yaw).ok_or((400, "no way to go"))?;
    if back { route.face(s.trail.yaw()); }
    let dock = match body.get("marker").filter(|_| !back) {
        None => None,
        Some(m) => {
            let id = m.as_u64().filter(|m| *m < 50).ok_or((400, "marker must be 0 to 49"))? as u8;
            if !s.marker_eye { return Err((409, "no camera for markers: GO1_MARKER_LENS and face in GO1_CAMERAS")); }
            Some(Dock::new(id, end, body.get("search").and_then(Value::as_bool).unwrap_or(false)))
        }
    };
    let left = route.left(here);
    (s.route, s.dock, s.goal, s.mission) = (Some(route), dock, Goal::Mission, if back { "returning" } else { "going" });
    Ok(left)
}

fn respond(req: tiny_http::Request, code: u16, body: Value) {
    let header = tiny_http::Header::from_bytes("Content-Type", "application/json").unwrap();
    let _ = req.respond(tiny_http::Response::from_string(body.to_string()).with_status_code(code).with_header(header));
}

fn main() {
    let robot = env("GO1_ROBOT", "192.168.123.161:8082");
    let listen = env("GO1_LISTEN", "127.0.0.1:8000");
    let on_robot = go1_proto::lockout::local_or_robot(&[&listen]);
    let token = env("GO1_API_TOKEN", "");
    // GO1_CAMERAS="face=http://192.168.123.13:8780/face.jpg,left=http://..."
    let cameras: Vec<(String, String)> = env("GO1_CAMERAS", "")
        .split(',')
        .filter_map(|kv| kv.split_once('=').map(|(k, v)| (k.to_string(), v.to_string())))
        .collect();
    if !on_robot && !cameras.iter().all(|c| c.1.starts_with("http://127.0.0.1:")) { panic!("Go1 hardware locked out: simulation images only"); }

    let shared = Arc::new(Mutex::new(Shared { goal: Goal::Passive, state: None, policy: None, last_rx: None, route: None, trail: Trail::default(), dock: None, mission: "none", sight: Sight::default(), marker_eye: false, heard: Instant::now() }));
    let backend = env("GO1_BACKEND", "sport");
    let policy = backend == "policy";
    // On the robot only our own controller: the sport backend would start Unitree's.
    if on_robot && !policy { eprintln!("go1d: locked out: --robot needs GO1_BACKEND=policy"); std::process::exit(78); }
    if !policy && backend != "sport" { panic!("GO1_BACKEND must be sport or policy"); }
    let lim = |k: &str, d: f32, cap: f32| env(k, "").parse::<f32>().map(|v| v.abs().min(cap)).unwrap_or(d);
    // The learned policy was trained for yaw within +-1 rad/s.
    let cap_yaw = if policy { 1.0 } else { CAP_YAW };
    let (max_vx, max_vy, max_yaw) = (lim("GO1_MAX_VX", MAX_VX, CAP_VX), lim("GO1_MAX_VY", MAX_VY, CAP_VY), lim("GO1_MAX_YAW", MAX_YAW, cap_yaw).min(cap_yaw));
    let sim = env("GO1_SIM", "") == "1";
    let sim_image = env("GO1_SIM_IMAGE", "");
    {
        let shared = shared.clone();
        if sim && !policy {
            eprintln!("go1d: SIMULATION, no robot is commanded");
            std::thread::spawn(move || sim_loop(shared));
        } else if policy {
            let addr = env("GO1_POLICY_ADDR", "127.0.0.1:8011");
            go1_proto::lockout::local_or_robot(&[&addr]);
            eprintln!("go1d: policy backend, go1-policy serve at {addr}");
            // GO1_POINTS_LISTEN: camera points (go1-proto points.rs). GO1_MAX_STEP: highest step to walk over, m.
            // GO1_POINTS_DELAY: age of a picture when its points arrive, ms.
            let points = env("GO1_POINTS_LISTEN", "");
            if !points.is_empty() {
                // On the robot the cameras are on other computers. Points move no motor.
                if !(on_robot && points.starts_with("192.168.123.161:")) { go1_proto::lockout::local_or_robot(&[&points]); }
                let delay = env("GO1_POINTS_DELAY", "0").parse().ok().filter(|v| *v <= 500).expect("GO1_POINTS_DELAY must be 0 to 500 ms");
                let step = env("GO1_MAX_STEP", "0.08").parse::<f32>().ok().filter(|v| (0.02..=0.15).contains(v)).expect("GO1_MAX_STEP must be 0.02 to 0.15");
                let shared = shared.clone();
                std::thread::spawn(move || sight_loop(shared, points, step, Duration::from_millis(delay)));
            }
            // GO1_MARKER_LENS: calibration file of the face camera (cameras/make_maps.py). With it /goto can end at a marker.
            // GO1_PICTURE_DELAY: age of a picture when go1-cam has answered, ms.
            let lens = env("GO1_MARKER_LENS", "");
            if !lens.is_empty() {
                let lens = go1_marker::Lens::read(&std::fs::read(&lens).expect("GO1_MARKER_LENS")).expect("GO1_MARKER_LENS is not a calibration file");
                let url = cameras.iter().find(|c| c.0 == "face").expect("GO1_MARKER_LENS needs face in GO1_CAMERAS").1.clone();
                let delay = env("GO1_PICTURE_DELAY", "0").parse().ok().filter(|v| *v <= 500).expect("GO1_PICTURE_DELAY must be 0 to 500 ms");
                shared.lock().unwrap().marker_eye = true;
                let shared = shared.clone();
                std::thread::spawn(move || marker::marker_loop(shared, url, lens, Duration::from_millis(delay)));
            }
            std::thread::spawn(move || policy_loop(shared, addr, [max_vx, max_vy, max_yaw]));
        } else {
            std::thread::spawn(move || control_loop(shared, robot));
        }
    }
    // GO1_FACE: address of go1-face, lights and speaker.
    let face = Some(env("GO1_FACE", "")).filter(|a| !a.is_empty()).map(|a| {
        if !(on_robot && a.starts_with("192.168.123.13:")) { go1_proto::lockout::local_or_robot(&[&a]); }
        let sock = Arc::new(UdpSocket::bind("0.0.0.0:0").expect("bind UDP"));
        sock.connect(&a).expect("GO1_FACE");
        let (shared, s) = (shared.clone(), sock.clone());
        std::thread::spawn(move || face_loop(shared, s));
        sock
    });
    let server = tiny_http::Server::http(&listen).expect("bind HTTP");
    eprintln!("go1d listening on {listen}");
    let gaits = if policy { json!(GAIT_NAMES) } else { json!(GAITS) };
    let limits = json!({ "backend": backend, "vx": max_vx, "vy": max_vy, "yaw": max_yaw, "duration": MAX_DURATION, "gait": gaits, "foot_raise": FOOT_RAISE, "body_height": BODY_HEIGHT, "jump_height": JUMP_HEIGHT, "jump_length": JUMP_LENGTH });

    // Twelve workers: slow cameras, on several open pages, must not hold up a stop.
    let work = || {
        for mut req in server.incoming_requests() {
            if !token.is_empty() {
                let ok = req.headers().iter().any(|h| h.field.equiv("Authorization") && h.value.as_str() == format!("Bearer {token}"));
                if !ok {
                    respond(req, 401, json!({ "error": "missing or wrong bearer token" }));
                    continue;
                }
            }
            let url = req.url().split('?').next().unwrap_or("").to_string();
            shared.lock().unwrap().heard = Instant::now();
            let post = *req.method() == tiny_http::Method::Post;
            let mut raw = String::new();
            let _ = req.as_reader().take(4096).read_to_string(&mut raw);
            let body: Value = serde_json::from_str(&raw).unwrap_or(json!({}));

            if post && needs_motors(&url) && motors_locked() { respond(req, 409, json!({ "error": LOCKED })); continue; }
            match (post, url.as_str()) {
                (false, "/") if req.headers().iter().any(|h| h.field.equiv("Accept") && h.value.as_str().contains("text/html")) => {
                    let h = tiny_http::Header::from_bytes("Content-Type", "text/html; charset=utf-8").unwrap();
                    let _ = req.respond(tiny_http::Response::from_string(PAGE).with_header(h));
                }
                (false, "/" | "/info") => respond(req, 200, json!({
                    "endpoints": ["GET /", "GET /info", "GET /state", "GET /camera/{name}.jpg", "GET /map", "POST /light", "POST /sound", "POST /move", "POST /jump", "POST /trick", "POST /get_up", "POST /goto", "POST /return", "POST /stop", "POST /stand", "POST /lie_down", "POST /passive"],
                    "cameras": if sim_image.is_empty() { cameras.iter().map(|c| c.0.clone()).collect::<Vec<_>>() } else { vec!["sim".into()] }, "limits": limits, "face": face.is_some() })),
                (false, "/state") => {
                    let v = state_json(&shared.lock().unwrap());
                    respond(req, 200, v)
                }
                (true, "/light") | (true, "/sound") => {
                    let Some(face) = &face else { respond(req, 404, json!({ "error": "no lights and speaker here: GO1_FACE is not set" })); continue; };
                    let cmd = if url == "/light" { light_command(&body) } else {
                        body.get("name").and_then(Value::as_str).filter(|n| ["ready", "warn", "fault", "low", "horn"].contains(n)).map(|n| format!("sound {n}"))
                    };
                    match cmd {
                        Some(c) => match face.send(c.as_bytes()) {
                            Ok(_) => respond(req, 202, json!({ "ok": true })),
                            Err(e) => respond(req, 502, json!({ "error": e.to_string() })),
                        },
                        None => respond(req, 400, json!({ "error": "light: color auto, off, rrggbb or a list of 12; sound: name ready, warn, fault, low or horn" })),
                    }
                }
                (false, "/map") => {
                    let map = shared.lock().unwrap().sight.map.clone();
                    if map.is_empty() { respond(req, 404, json!({ "error": "no camera points yet" })); continue; }
                    let _ = req.respond(tiny_http::Response::from_data(map));
                }
                (false, u) if u.starts_with("/camera/") && u.ends_with(".jpg") => {
                    let name = &u[8..u.len() - 4];
                    if sim {
                        match std::fs::read(&sim_image) {
                            Ok(jpg) => {
                                let h = tiny_http::Header::from_bytes("Content-Type", "image/jpeg").unwrap();
                                let _ = req.respond(tiny_http::Response::from_data(jpg).with_header(h));
                            }
                            Err(_) => respond(req, 502, json!({ "error": "set GO1_SIM_IMAGE to a JPEG file" })),
                        }
                        continue;
                    }
                    match cameras.iter().find(|c| c.0 == name) {
                        None => respond(req, 404, json!({ "error": "unknown camera" })),
                        Some((_, cam_url)) => match http_get(cam_url) {
                            Ok(jpg) => {
                                let h = tiny_http::Header::from_bytes("Content-Type", "image/jpeg").unwrap();
                                let _ = req.respond(tiny_http::Response::from_data(jpg).with_header(h));
                            }
                            Err(e) => respond(req, 502, json!({ "error": format!("camera not available: {e}") })),
                        },
                    }
                }
                (true, "/stand") | (true, "/stop") => {
                    let mut s = shared.lock().unwrap();
                    // /stop never makes a lying robot stand up.
                    if s.goal == Goal::Mission { (s.route, s.mission) = (None, "cancelled"); }
                    if url == "/stand" || matches!(s.goal, Goal::Move { .. } | Goal::Mission) {
                        s.goal = Goal::Stand;
                    }
                    drop(s);
                    respond(req, 200, json!({ "ok": true }))
                }
                (true, "/lie_down") => {
                    shared.lock().unwrap().goal = Goal::LieDown { since: Instant::now() };
                    respond(req, 200, json!({ "ok": true }))
                }
                (true, "/passive") => {
                    shared.lock().unwrap().goal = Goal::Passive;
                    respond(req, 200, json!({ "ok": true }))
                }
                (true, "/goto") | (true, "/return") => {
                    let mut s = shared.lock().unwrap();
                    let answer = start_mission(&mut s, &body, url == "/return", max_vx, max_yaw);
                    drop(s);
                    match answer {
                        Ok(m) => respond(req, 202, json!({ "ok": true, "metres": r3(m) })),
                        Err((code, why)) => respond(req, code, json!({ "error": why })),
                    }
                }
                (true, "/restart") => {
                    let stopped = shared.lock().unwrap().policy.is_some_and(|p| p.phase == Phase::Stopped);
                    if !service() { respond(req, 409, json!({ "error": "needs go1-start" })); }
                    else if !stopped { respond(req, 409, json!({ "error": "the motors are not stopped" })); }
                    else { respond(req, 202, json!({ "ok": true })); restart("asked"); }
                }
                (true, "/get_up") => {
                    let mut s = shared.lock().unwrap();
                    let fallen = s.policy.is_some_and(|p| p.phase == Phase::Stopped && p.core_fault == go1_proto::core::TILT_FAULT);
                    if fallen { s.goal = Goal::GetUp { until: Instant::now() + Duration::from_secs(2) }; }
                    drop(s);
                    if fallen { respond(req, 202, json!({ "ok": true })) } else { respond(req, 409, json!({ "error": "the robot has not fallen" })) }
                }
                (true, "/trick") => {
                    let which = TRICKS.iter().position(|t| body.get("name").and_then(Value::as_str) == Some(t.0));
                    let Some(which) = which.filter(|_| policy) else { respond(req, 400, json!({ "error": "unknown trick", "names": TRICKS.map(|t| t.0) })); continue; };
                    let secs: f32 = TRICKS[which].1.iter().map(|k| k.1).sum();
                    let mut s = shared.lock().unwrap();
                    let ready = matches!(s.goal, Goal::Stand) && s.policy.is_some_and(|p| p.phase == Phase::Standing);
                    if ready { s.goal = Goal::Trick { which: which as u8, until: Instant::now() + Duration::from_secs_f32(secs + 0.2) }; }
                    drop(s);
                    if ready { respond(req, 202, json!({ "ok": true, "seconds": secs })) }
                    else { respond(req, 409, json!({ "error": "the robot must stand still; POST /stand and wait until state.phase is standing" })) }
                }
                (true, "/jump") => {
                    let (h, l) = match (num(&body, "height", 0.1), num(&body, "length", 0.0)) {
                        (Ok(h), Ok(l)) => (h, l),
                        (Err(e), _) | (_, Err(e)) => { respond(req, 400, json!({ "error": e })); continue; }
                    };
                    if !policy { respond(req, 400, json!({ "error": "jump needs GO1_BACKEND=policy" })); continue; }
                    if !(JUMP_HEIGHT.0..=JUMP_HEIGHT.1).contains(&h) || !(JUMP_LENGTH.0..=JUMP_LENGTH.1).contains(&l) {
                        respond(req, 400, json!({ "error": "over limit", "limits": limits }));
                        continue;
                    }
                    let mut s = shared.lock().unwrap();
                    let ready = matches!(s.goal, Goal::Stand) && s.policy.is_some_and(|p| p.phase == Phase::Standing);
                    if ready { s.goal = Goal::Jump { height: h, length: l, until: Instant::now() + Duration::from_millis(200) }; }
                    drop(s);
                    if ready { respond(req, 202, json!({ "ok": true, "height": h, "length": l })) }
                    else { respond(req, 409, json!({ "error": "the robot must stand still; POST /stand and wait until state.phase is standing" })) }
                }
                (true, "/move") => {
                    let parsed = (|| -> Result<(f32, f32, f32, f32, f32, f32, f32), String> {
                        // Policy backend: gait by name, stored as its index. Sport backend: Unitree gait number.
                        let gait = if policy {
                            match body.get("gait") {
                                None => 0.0,
                                Some(g) => g.as_str().and_then(|n| GAIT_NAMES.iter().position(|x| *x == n)).ok_or("gait must be trot, pronk, pace or bound")? as f32,
                            }
                        } else { num(&body, "gait", 1.0)? };
                        Ok((num(&body, "vx", 0.0)?, num(&body, "vy", 0.0)?, num(&body, "yaw", 0.0)?, num(&body, "duration", 1.0)?,
                            gait, num(&body, "foot_raise", 0.0)?, num(&body, "body_height", 0.0)?))
                    })();
                    let (vx, vy, yaw, d, gait, foot, height) = match parsed {
                        Ok(p) => p,
                        Err(e) => { respond(req, 400, json!({ "error": e })); continue; }
                    };
                    let careful = body.get("obstacle_stop").and_then(Value::as_bool).unwrap_or(true);
                    let gait_ok = gait.fract() == 0.0 && if policy { (gait as usize) < GAIT_NAMES.len() } else { GAITS.contains(&(gait as u8)) };
                    let in_range = |v: f32, r: (f32, f32)| v >= r.0 && v <= r.1;
                    if vx.abs() > max_vx || vy.abs() > max_vy || yaw.abs() > max_yaw || !(d > 0.0 && d <= MAX_DURATION)
                        || !gait_ok || !in_range(foot, FOOT_RAISE) || !in_range(height, BODY_HEIGHT) {
                        respond(req, 400, json!({ "error": "over limit", "limits": limits }));
                        continue;
                    }
                    let mut s = shared.lock().unwrap();
                    let ready = s.policy.map_or(true, |p| matches!(p.phase, Phase::Standing | Phase::Walking));
                    if !matches!(s.goal, Goal::Stand | Goal::Move { .. }) || !ready {
                        drop(s);
                        respond(req, 409, json!({ "error": "robot is not standing yet; POST /stand and wait until state.standing is true" }));
                        continue;
                    }
                    s.goal = Goal::Move {
                        cmd: HighCmd { mode: Mode::VelWalk, gait: gait as u8, vx, vy, yaw_speed: yaw, foot_raise: foot, body_height: height },
                        until: Instant::now() + Duration::from_secs_f32(d), careful,
                    };
                    drop(s);
                    respond(req, 202, json!({ "ok": true, "moving_for_s": d }))
                }
                _ => respond(req, 404, json!({ "error": "not found" })),
            }
        }
    };
    std::thread::scope(|t| { for _ in 0..12 { t.spawn(work); } });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn locked_motors_get_no_orders_but_stop_works() {
        assert!(locked(Some("watch")) && !locked(Some("drive")) && !locked(None));
        for u in ["/stand", "/lie_down", "/move", "/jump", "/trick", "/get_up", "/goto", "/return"] { assert!(needs_motors(u), "{u}"); }
        for u in ["/stop", "/passive", "/restart", "/light"] { assert!(!needs_motors(u), "{u}"); }
    }
}
