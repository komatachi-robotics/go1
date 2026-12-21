//! go1-agent: the slow "thinking" layer for a Go1.
//!
//! Each step: read state and a camera image from go1d, let a vision-language model
//! choose one bounded action, execute it through go1d, look again. go1d enforces the
//! speed and duration limits; this program adds a step limit.
//!
//!   go1-agent "walk to the red rug and stop in front of it"
//!
//! Environment: GO1_API (default 192.168.123.15:8000), GO1_API_TOKEN, GO1_CAMERA (default face),
//!              GO1_AGENT_MAX_STEPS (default 20). Claude credentials: `ant auth login` or ANTHROPIC_API_KEY.

use anthropic::types::beta::messages::{
    BetaBase64ImageSourceMediaType, BetaContentBlock, BetaContentBlockParam, BetaEffortLevel, BetaFallbacksParam,
    BetaImageBlockParam, BetaMessageParam, BetaOutputConfig, BetaStopReason, BetaThinkingConfigAdaptive, BetaTool,
    BetaToolUseBlock, MessageCreateParams,
};
use anthropic::Client;
use std::io::{Read, Write};
use std::net::TcpStream;
use std::time::Duration;

const SYSTEM: &str = "You drive a Unitree Go1 quadruped robot through its front camera.

The image is one wide-angle fisheye view (464 x 400). The camera is at the robot's head, about 30 cm above the floor when the robot stands. Straight ahead is the centre of the image. The dark blue ring is the lens edge. Fisheye images make far objects look smaller and farther than they are.

After each action you get the new robot state and a new image. Work in small steps:
- Turn with `move` using yaw only (positive yaw turns left) until the target is centred, then walk forward.
- A forward step is at most 0.3 m/s for at most 2 seconds. Use shorter steps near objects.
- Never walk toward a person, a cable, a stair edge or an object closer than about half a metre. If the way is not clearly free, turn or stop.
- The robot must stand before it can move. Use `stand` if the state says it is not standing.
- `range_obstacle_m` in the state gives distances from the robot's own sensors; a value below 0.4 in the direction of travel means stop.
- When the goal is reached, or cannot be reached safely, call `finish` with a short report. Do not continue after that.

Call exactly one tool per turn. Before the call, write one short sentence that says what you see and why you choose the action.";

/// Walk or turn for a short, bounded time. The robot stops by itself at the end.
#[derive(serde::Deserialize, schemars::JsonSchema)]
struct MoveInput {
    /// Forward speed in m/s. Negative is backward. Limit 0.5.
    vx: f64,
    /// Sideways speed in m/s. Positive is left. Limit 0.25.
    vy: f64,
    /// Turn rate in rad/s. Positive turns left. Limit 0.8.
    yaw: f64,
    /// Duration in seconds, more than 0 and at most 4.
    duration: f64,
}

/// No input.
#[derive(serde::Deserialize, schemars::JsonSchema)]
struct NoInput {}

/// End the task.
#[derive(serde::Deserialize, schemars::JsonSchema)]
struct FinishInput {
    /// True if the goal was reached.
    success: bool,
    /// One or two sentences: what happened and where the robot is now.
    report: String,
}

struct Api {
    host: String,
    token: String,
}

impl Api {
    fn request(&self, method: &str, path: &str, body: &str) -> Result<(u16, Vec<u8>), String> {
        let addr = self.host.parse().map_err(|_| format!("GO1_API must be ip:port, got {}", self.host))?;
        let mut s = TcpStream::connect_timeout(&addr, Duration::from_secs(3)).map_err(|e| format!("cannot reach go1d: {e}"))?;
        s.set_read_timeout(Some(Duration::from_secs(8))).ok();
        let mut head = format!("{method} {path} HTTP/1.0\r\nHost: {}\r\nContent-Length: {}\r\n", self.host, body.len());
        if !self.token.is_empty() {
            head.push_str(&format!("Authorization: Bearer {}\r\n", self.token));
        }
        write!(s, "{head}\r\n{body}").map_err(|e| e.to_string())?;
        let mut buf = Vec::new();
        s.read_to_end(&mut buf).map_err(|e| e.to_string())?;
        let split = buf.windows(4).position(|w| w == b"\r\n\r\n").ok_or("bad response from go1d")?;
        let status = std::str::from_utf8(&buf[..split]).ok().and_then(|h| h.split_whitespace().nth(1)).and_then(|c| c.parse().ok()).ok_or("bad status line")?;
        Ok((status, buf[split + 4..].to_vec()))
    }

    /// State without the long per-joint list, as compact JSON text.
    fn state(&self) -> String {
        match self.request("GET", "/state", "") {
            Ok((200, body)) => match serde_json::from_slice::<serde_json::Value>(&body) {
                Ok(mut v) => {
                    if let Some(o) = v.as_object_mut() {
                        o.remove("joints");
                        o.remove("imu");
                        o.remove("foot_force");
                    }
                    v.to_string()
                }
                Err(e) => format!("state not readable: {e}"),
            },
            Ok((code, body)) => format!("go1d returned http {code}: {}", String::from_utf8_lossy(&body)),
            Err(e) => e,
        }
    }

    fn image(&self, camera: &str) -> Option<Vec<u8>> {
        match self.request("GET", &format!("/camera/{camera}.jpg"), "") {
            Ok((200, jpg)) if jpg.starts_with(&[0xFF, 0xD8]) => Some(jpg),
            _ => None,
        }
    }

    fn post(&self, path: &str, body: &str) -> String {
        match self.request("POST", path, body) {
            Ok((code, body)) => format!("http {code} {}", String::from_utf8_lossy(&body)),
            Err(e) => e,
        }
    }
}

/// What the model sees after an action: a text block with the state, then the camera image.
fn observation(api: &Api, camera: &str, note: &str) -> Vec<BetaContentBlockParam> {
    let mut blocks = Vec::new();
    match api.image(camera) {
        Some(jpg) => {
            blocks.push(BetaContentBlockParam::text(format!("{note}\nState: {}\nCamera image:", api.state())));
            blocks.push(BetaImageBlockParam::from_bytes(jpg, BetaBase64ImageSourceMediaType::Jpeg).into());
        }
        None => blocks.push(BetaContentBlockParam::text(format!(
            "{note}\nState: {}\nNo camera image is available. Do not move without an image; call finish.", api.state()))),
    }
    blocks
}

enum Outcome {
    Continue(String),
    Finished { success: bool, report: String },
}

fn run_tool(api: &Api, call: &BetaToolUseBlock) -> Outcome {
    match call.name.as_str() {
        "move" => match call.parse_input::<MoveInput>() {
            Ok(m) => {
                let body = serde_json::json!({ "vx": m.vx, "vy": m.vy, "yaw": m.yaw, "duration": m.duration }).to_string();
                let reply = api.post("/move", &body);
                if reply.starts_with("http 202") {
                    // Wait for the move to end and the body to settle before the next look.
                    std::thread::sleep(Duration::from_secs_f64(m.duration.clamp(0.0, 4.0) + 0.8));
                }
                Outcome::Continue(format!("move -> {reply}"))
            }
            Err(e) => Outcome::Continue(format!("move rejected: {e}")),
        },
        "stand" => {
            let reply = api.post("/stand", "");
            std::thread::sleep(Duration::from_secs(4));
            Outcome::Continue(format!("stand -> {reply}"))
        }
        "lie_down" => {
            let reply = api.post("/lie_down", "");
            std::thread::sleep(Duration::from_secs(4));
            Outcome::Continue(format!("lie_down -> {reply}"))
        }
        "finish" => match call.parse_input::<FinishInput>() {
            Ok(f) => Outcome::Finished { success: f.success, report: f.report },
            Err(e) => Outcome::Continue(format!("finish rejected: {e}")),
        },
        name => Outcome::Continue(format!("unknown tool: {name}")),
    }
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let goal = std::env::args().skip(1).collect::<Vec<_>>().join(" ");
    if goal.is_empty() {
        eprintln!("usage: go1-agent <goal in plain words>");
        std::process::exit(2);
    }
    let env = |k: &str, d: &str| std::env::var(k).unwrap_or_else(|_| d.to_string());
    let api = Api { host: env("GO1_API", "192.168.123.15:8000"), token: env("GO1_API_TOKEN", "") };
    go1_proto::lockout::simulation(&[&api.host]);
    let camera = env("GO1_CAMERA", "face");
    let max_steps: usize = env("GO1_AGENT_MAX_STEPS", "20").parse().unwrap_or(20);
    let client = Client::from_env()?;

    let mut first = vec![BetaContentBlockParam::text(format!("Goal: {goal}"))];
    first.extend(observation(&api, &camera, "Start."));

    let mut params = MessageCreateParams::new("claude-opus-5-5", [BetaMessageParam::user(first)], 16000)
        .system(SYSTEM)
        .add_beta("server-side-fallback-2026-07-01")
        .fallbacks(BetaFallbacksParam::Default)
        .thinking(BetaThinkingConfigAdaptive::new())
        .output_config(BetaOutputConfig::new().effort(BetaEffortLevel::Medium))
        .add_tool(BetaTool::for_type::<MoveInput>("move").description("Walk or turn for a short, bounded time. The robot stops by itself at the end."))
        .add_tool(BetaTool::for_type::<NoInput>("stand").description("Stand up and hold. Needed before any move."))
        .add_tool(BetaTool::for_type::<NoInput>("lie_down").description("Lie down and switch the motors off."))
        .add_tool(BetaTool::for_type::<FinishInput>("finish").description("End the task and report."));

    for step in 1..=max_steps {
        let mut reply = client.beta().messages().create(&params).await?;
        reply.content.retain(|b| !matches!(b, BetaContentBlock::Text(t) if t.text.is_empty()));
        let said = reply.text();
        if !said.trim().is_empty() {
            println!("[{step}] {}", said.trim());
        }
        match &reply.stop_reason {
            Some(BetaStopReason::ToolUse) => {
                let calls: Vec<BetaToolUseBlock> = reply.tool_uses().cloned().collect();
                let mut blocks: Vec<BetaContentBlockParam> = Vec::new();
                let mut finished = None;
                let mut notes = Vec::new();
                for (i, call) in calls.iter().enumerate() {
                    // One action per look: later calls in the same turn are refused, not run blind.
                    if i > 0 || finished.is_some() {
                        blocks.push(call.error_result("Not run: only one action per turn.").into());
                        continue;
                    }
                    println!("[{step}] -> {} {}", call.name, call.input);
                    match run_tool(&api, call) {
                        Outcome::Continue(note) => {
                            println!("[{step}]    {note}");
                            blocks.push(call.result(note.clone()).into());
                            notes.push(note);
                        }
                        Outcome::Finished { success, report } => {
                            blocks.push(call.result("Task ended.").into());
                            finished = Some((success, report));
                        }
                    }
                }
                if let Some((success, report)) = finished {
                    println!("{}: {report}", if success { "DONE" } else { "STOPPED" });
                    return Ok(());
                }
                blocks.extend(observation(&api, &camera, "After the action."));
                params = params.add_message(reply).add_message(BetaMessageParam::user(blocks));
            }
            Some(BetaStopReason::EndTurn) => {
                println!("The model ended without a finish call.");
                break;
            }
            other => {
                eprintln!("Stopped by the API: {other:?}");
                break;
            }
        }
    }
    // Never leave a move running when the loop ends for any reason.
    println!("stop -> {}", api.post("/stop", ""));
    Ok(())
}
