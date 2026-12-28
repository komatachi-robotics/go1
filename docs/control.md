# Control

`go1-core` runs the joint loop at 500 Hz, `go1-policy` the learned walk at 50 Hz, `go1d` takes orders. The firmware in the motor
board and in the battery is Unitree's.

## On the robot

`make arm`, then `python tools/robot.py look | gentle | full`. It copies the programs to the Pi, starts them, and
forwards the control page to http://127.0.0.1:8000.

| Mode | Motors | Robot |
|---|---|---|
| `look` | No permission, zero torque | Lying folded |
| `gentle` | At most 0.5 rad/s and 5 N·m per joint | On a stand, legs hanging or folded |
| `full` | All skills | On the floor, lying folded |

Only `go1-core --robot` reaches the motor board, only on the Pi, and only after the operator types `go`. It refuses
to start while Unitree's controller runs. Enter, Ctrl-C or a lost SSH connection takes the permission back and
brakes the joints. A braked robot sinks to the floor. The handheld remote stops it too.

Rehearse in simulation first: `sim/check_stand.py`. Measured with `look` on 2026-12-22: loop wake-up at most 31 µs
late in 15 s, one policy step 0.12 ms (median). `gentle` ran on the robot on
2026-12-22: legs from folded to the standing pose in the air and back, no fault, all loops on time. The hips open first,
because limp legs cross on a stand. `full` has not run on the robot yet.

## Reproduce the simulation

Use an isolated host with no forwarding to hardware. Install Rust, Python
with MuJoCo and NumPy, Bash and bc. Set MENAGERIE to the directory containing
the Go1 scene.xml from MuJoCo Menagerie and PY to the Python interpreter.
Set CARGO_TARGET_DIR to an absolute path on the build volume. From the
repository root run these commands. Cargo needs cached dependencies for
offline builds, which can be populated with `cargo fetch --locked`.

```sh
cargo tree --locked --offline -p go1-core -p go1-policy -e normal
cargo test --locked --offline --workspace
cargo build --locked --offline --workspace
cargo build --locked --offline --release -p go1-core -p go1-policy
python3 -B tests/test_lockout.py
python3 -B tests/test_faults.py
OUT="$(mktemp -d "$CARGO_TARGET_DIR/bms-walk.XXXXXXXX")" python3 -B sim/check_sim_battery.py
```

The last check runs a four-second walking command inside a longer
simulation session. It verifies the battery reports while the policy
owns the control connection. The synthetic pack has 90% charge,
six cells at 4096 mV each and a current of −1200 mA. These fixed
values test the data path. They do not model discharge.

## Battery output

In simulation, an optional GO1_SIM_BMS variable selects a UDP destination
in the form `127.0.0.1:PORT` with a nonzero port. Leave it unset to disable
the output. The observer never subscribes to the joint control socket.
The controller sends JSON from a separate nonblocking socket at most
five times per second. It drops a report if the socket cannot send.
Every report includes `simulation: true`. Keep simulated reports separate
from live monitoring. The channel has no power or motor commands.

Valid reports include the board tick, charge percentage, signed current
in mA, cycles, raw BMS status, firmware version bytes, four temperatures
in °C, six cell voltages and their sum in mV. Three consecutive reports
at or below 25% produce a low advisory. This is a simulation default.
A controller fault, stale state or implausible six-cell layout produces
unknown with null charge. The existing safety gate still treats zero
charge as an invalid motor state. Consumers must expire missing reports
themselves. The smoke check allows at most 750 ms between samples.

The compressed feedback format and independent SDK comparison are
documented in [battery telemetry](battery.md). A decoder
needs a source of fresh packets. The simulation sender cannot retrieve
charge from the physical pack.

## Architecture

Four layers. Each lower layer is faster, simpler and has the last word on safety.

```
 Server / Pi        go1-voice, go1-body   the AI agent: "what to do"
      |  HTTP
 Pi .161            go1d                  orders, routes, height map, obstacle stop
                    go1-policy            learned walk, 50 Hz
      |  UDP, fixed binary packets, 248 bytes down / 200 bytes up
 Pi .161            go1-core           500 Hz, real-time, safety layer    (joint level)
      |  UDP LowCmd / LowState
 MCU .10            motor board        motor current loops
```

In the [terrain experiment](training.md), simulated depth feeds the Rust height map and a separate PPO policy. The deployed walking policy has no depth input.

Design rules:

- **The real-time loop is one thread with no locks and no allocation.** It sleeps to absolute deadlines, runs at FIFO priority 80 with locked memory on a CPU core that the kernel keeps free (`isolcpus`), on the Pi's PREEMPT_RT kernel.
- **Fixed binary packets between layers.** No parser, no discovery, no broker. One packet each way per tick. Four computers on one switch do not need more.
- **Each layer times out the layer above.** The simulated core latches a damping request after 100 ms without a target. The simulated policy server stops after 300 ms without a command.
- **A policy cannot reach the motors directly.** `go1-core` clamps angle, gain and torque, limits target speed, starts softly, and latches a braked stop on tilt, motor heat, joint overspeed, a non-finite number or a lost motor link.

### Measured on the robot

| What | Result |
|---|---|
| `go1-core` wake-up delay on the Pi, plain scheduling | mean 127-148 us, worst 3.3 ms, 7-16 % of ticks more than 200 us late |
| Same, real-time (FIFO 80, locked memory, isolated core 3) | mean 14 us, worst 28 us, no late tick |
| Motor state rate from the board | 1000 Hz |
| State packets to a client on the Mac | 500 Hz |
| `go1-terrain`, 100 000 points into the map (one Mac core) | 0.4 ms |
| Unitree's own point cloud (front camera) | 660 points at 10 Hz: too coarse for a height map |

## go1d HTTP API

Use an isolated machine with no forwarding to a controller. The commands below
use the simulated HTTP daemon and a local client.

```sh
GO1_SIM=1 GO1_LISTEN=127.0.0.1:8017 go1d
# In another terminal
GO1_SIM=1 GO1_API=127.0.0.1:8017 go1ctl state
```

| Endpoint | Function |
|---|---|
| `GET /state` | Battery, pose, speed, IMU, joints, foot force, obstacle ranges |
| `GET /camera/{name}.jpg` | Newest frame from a camera agent |
| `POST /stand` | Stand up and hold |
| `POST /move` | `{"vx":0.2,"vy":0,"yaw":0,"duration":1.5}`; limited speed and duration; stops by itself |
| `POST /stop` | Stop a move; does not make a lying robot stand up |
| `POST /trick` | `{"name":"bow"}`; bow, sit, wiggle, look_around, dance, pushups, twist, roll, party or wave, from standing; all feet stay on the ground, only `wave` lifts the front right paw; `diagonal_right` and `diagonal_left` lift that front paw and the opposite hind leg (simulation only so far); `POST /stop` ends it early; policy backend only |
| `POST /jump` | `{"height":0.15,"length":0.3}`; one jump from standing, 0.06-0.30 m high, 0-0.9 m long; policy backend only |
| `POST /lie_down` | Lie down, then motors off |
| `POST /passive` | Return to the passive goal. The historical sport backend still transmits IDLE |

The API stop endpoint can request a standing posture. It cannot provide
independent emergency stopping. For offline packet analysis see
[battery usage and packet replay](battery.md).

## Handheld remote

The remote works without Wi-Fi: its 40 bytes arrive inside every motor state packet. `go1-core` passes them on to
`go1d`, which applies the same limits and the same obstacle stop as for the page.

| Remote | Robot |
|---|---|
| Left stick / right stick | Walk forward and sideways / turn |
| Up, down | Speed: 20 to 100 % of the limit, 50 % at the start |
| R2 held | No obstacle stop |
| L2 + A | Stand up. When it stands: lie down |
| L2 + X | Get up after a fall |
| L2 + Start | After a stop: free the motors and start again (only under `go1-start`) |
| L2 + Y | Walk back the way it came |
| L1 + A | Jump 10 cm |
| **L2 + B**, or Select + Start | **Stop the motors.** `go1-core` does this itself, before any other command |

- The sticks have priority over the page and end a mission.
- After a new connection the sticks count only when they were in the middle once.
- Remote off: the robot stops within 0.2 s. If the last values keep coming, exactly equal, with a stick pushed, it stops after 3 s.

`sim/check_remote.py` tests all of this in simulation. **Not yet checked on the robot:** the byte layout, which comes from
the Unitree SDK, and what the receiver sends when the remote is out of reach. Check both with `go1-watch` before the first drive.

## Start at power-on

`go1-start` runs `go1-core`, `go1-policy` and `go1d` on the robot's Pi, so that no other computer is needed.

```bash
make arm
deploy/pi/start.sh watch    # no motor permission: state, map, lights
deploy/pi/start.sh drive    # with motor permission, from the next power-on
deploy/pi/start.sh update   # the version built here, same mode: docs/updates.md
deploy/pi/start.sh back     # the version before
deploy/pi/start.sh state
deploy/pi/start.sh off
```

- In `drive` the robot lies still until somebody presses L2 + A. Then the remote alone is enough.
- One of the programs ends: the joints brake for 3 s, then all start again with free motors.
- A stop before it stood up, for example because somebody carried it: ready again by itself when it lies folded.
- Any other stop waits for a person: L2 + Start, or `POST /restart`. The braked legs then become free, and the robot sinks down.
- Unitree's controller must not start at power-on. `start.sh` checks this and stops if it does.
- `tools/robot.py` and `go1-start` cannot run together.

`sim/check_start.py` tests this in simulation. **Not yet run on the robot.**

## Low-level joint protocol

`go1_proto::low` has the joint-level command (`LowCmd`: angle, velocity, torque, Kp, Kd for 12 joints, UDP `192.168.123.10:8007`) and the state decoder. This is the base for learned locomotion policies (jumps, steps, rough ground). The encoder clamps torque and gains and replaces non-finite numbers with zero. Unitree's own controller must be out of the loop when you use it.

## Control page

`make drive` starts a simulated robot. Open http://127.0.0.1:8000. The page
shows the picture, battery, attitude and faults. Drive with the pads, a gamepad,
or W A S D and Q E. Space stops. Commands last 0.3 s, so the robot also stops when the
page closes. After a fault the page shows the reason and a new robot starts.
`go1d` serves the page. Other clients get JSON from `/info` and `/state`.
