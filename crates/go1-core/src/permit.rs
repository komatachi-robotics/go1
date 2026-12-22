//! One local permit per simulation process. No network arming path.
//! The process id and time distinguish restarts, not an authentication secret.
use std::io::{Read, Write};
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
        let mut input = std::io::stdin().lock();
        let expected = format!("{challenge}\n");
        let mut reply = vec![0; expected.len()];
        if input.read_exact(&mut reply).is_ok() && reply == expected.as_bytes() {
            STATUS.store(OPEN, Ordering::Release);
            // Any byte, EOF or read failure revokes permission, even a partial STOP.
            let _ = input.read_exact(&mut [0]);
        }
        STATUS.store(CLOSED, Ordering::Release);
    });
}

pub fn open() -> bool {
    STATUS.load(Ordering::Acquire) == OPEN
}
