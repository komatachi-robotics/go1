//! One local permit per simulation process. No network arming path.
//! The process id and time distinguish restarts, not an authentication secret.
use std::io::{BufRead, Write};
use std::sync::atomic::{AtomicU8, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

const WAIT: u8 = 0;
const OPEN: u8 = 1;
const CLOSED: u8 = 2;
static STATUS: AtomicU8 = AtomicU8::new(WAIT);

pub fn start() {
    std::thread::spawn(|| {
        let stamp = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let challenge = format!("SIM-{}-{stamp}", std::process::id());
        println!("{challenge}");
        let _ = std::io::stdout().flush();
        let mut lines = std::io::stdin().lock().lines();
        if matches!(lines.next(), Some(Ok(s)) if s == challenge) {
            STATUS.store(OPEN, Ordering::Release);
            // STOP, any other line, EOF or read failure permanently revokes permission.
            let _ = lines.next();
        }
        STATUS.store(CLOSED, Ordering::Release);
    });
}

pub fn open() -> bool {
    STATUS.load(Ordering::Acquire) == OPEN
}
