//! Runs go1-core, go1-policy and go1d together, without a computer beside the robot.
//!
//!   go1-start watch [--robot]    no motor permission: zero torque; state, map and lights work
//!   go1-start drive [--robot]    with motor permission: the handheld remote is enough
//!
//! The three programs belong together: when one ends, the permission goes back first (go1-core brakes the joints), then
//! all three start again with free motors. go1d ends by itself for a restart, see `restart` there.
//! The programs are in the directory of this one, the settings come from the environment (deploy/pi/go1.env).
//! With --robot this runs as root and go1d as the user of GO1_USER.
use std::io::{BufRead, BufReader, Write};
use std::os::unix::process::CommandExt;
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

/// Time for the joints to brake a falling robot before the motors become free.
const BRAKE: Duration = Duration::from_secs(3);
const AGAIN: Duration = Duration::from_secs(2);
/// go1-core refuses to run, for example because Unitree's controller runs.
const REFUSED: Duration = Duration::from_secs(5);

static END: AtomicBool = AtomicBool::new(false);
extern "C" fn end(_: libc::c_int) { END.store(true, Ordering::Relaxed); }

fn wait(d: Duration) {
    let until = std::time::Instant::now() + d;
    while !END.load(Ordering::Relaxed) && std::time::Instant::now() < until { std::thread::sleep(Duration::from_millis(50)); }
}

/// Ends its program when dropped.
struct Running(&'static str, Child);
impl Running {
    fn start(name: &'static str, c: &mut Command) -> Result<Running, String> {
        c.spawn().map(|p| Running(name, p)).map_err(|e| format!("{name}: {e}"))
    }
    fn ended(&mut self) -> Option<String> {
        self.1.try_wait().ok().flatten().map(|s| format!("{} ended: {s}", self.0))
    }
}
impl Drop for Running {
    fn drop(&mut self) {
        let _ = self.1.kill();
        let _ = self.1.wait();
    }
}

/// One run of the three programs. Returns why it ended and the pause before the next.
fn run(drive: bool, robot: Option<u32>) -> (String, Duration) {
    let dir = std::env::current_exe().ok().and_then(|p| p.parent().map(|d| d.to_path_buf())).unwrap_or_default();
    let flag = robot.map(|_| "--robot");
    let program = |n: &str| Command::new(dir.join(n));
    let mut core = match Running::start("go1-core", program("go1-core").args(flag).stdin(Stdio::piped()).stdout(Stdio::piped())) {
        Ok(c) => c,
        Err(e) => return (e, REFUSED),
    };
    let mut code = String::new();
    let _ = BufReader::new(core.1.stdout.take().unwrap()).read_line(&mut code);
    if !code.ends_with('\n') { return ("go1-core refused to start".into(), REFUSED); }
    let mut permission = core.1.stdin.take();

    let mut policy = if robot.is_some() {
        let mut c = Command::new("chrt");
        c.args(["-f", "50", "taskset", "-c", "2"]).arg(dir.join("go1-policy"));
        c
    } else { program("go1-policy") };
    let mut api = program("go1d");
    if let Some(user) = robot { api.uid(user); }
    let rest = Running::start("go1-policy", policy.arg("serve").args(flag).stdin(Stdio::null()))
        .and_then(|p| Ok([Running::start("go1d", api.args(flag).env("GO1_SERVICE", "1").env("GO1_MODE", if drive { "drive" } else { "watch" }).stdin(Stdio::null()))?, p]));
    let mut rest = match rest { Ok(r) => r, Err(e) => return (e, REFUSED) };
    if drive {
        let sent = permission.as_mut().is_some_and(|p| p.write_all(code.as_bytes()).and_then(|_| p.flush()).is_ok());
        if !sent { return ("go1-core took no permission".into(), AGAIN); }
    }
    eprintln!("go1-start: running, {}", if drive { "the motors have permission" } else { "no motor permission" });
    let why = loop {
        if END.load(Ordering::Relaxed) { break "asked to end".to_string(); }
        if let Some(why) = core.ended().or_else(|| rest.iter_mut().find_map(Running::ended)) { break why; }
        std::thread::sleep(Duration::from_millis(50));
    };
    drop(permission);
    if drive && core.ended().is_none() { std::thread::sleep(BRAKE); }
    drop(rest);
    drop(core);
    (why, AGAIN)
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let args: Vec<&str> = args.iter().map(String::as_str).collect();
    let (drive, robot) = match args[..] {
        ["watch"] => (false, false),
        ["drive"] => (true, false),
        ["watch", "--robot"] => (false, true),
        ["drive", "--robot"] => (true, true),
        _ => { eprintln!("usage: go1-start watch|drive [--robot]"); std::process::exit(2); }
    };
    let user = robot.then(|| std::env::var("GO1_USER").ok().and_then(|v| v.parse().ok()).filter(|u| *u != 0).unwrap_or(1000));
    // SAFETY: the handler only stores a flag.
    unsafe {
        libc::signal(libc::SIGTERM, end as *const () as libc::sighandler_t);
        libc::signal(libc::SIGINT, end as *const () as libc::sighandler_t);
    }
    let mut last = String::new();
    while !END.load(Ordering::Relaxed) {
        let (why, pause) = run(drive, user);
        if why != last { eprintln!("go1-start: {why}"); }
        last = why;
        wait(pause);
    }
}
