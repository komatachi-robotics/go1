# Control

Unitree supplies two different layers. The Pi application
`Legged_sport` turns high-level commands into joint targets. The embedded
motor board runs the current loops and supplies joint and battery feedback.
The original app bridge `appTransit` forwards a battery record to MQTT.
Starting either vendor application is unnecessary for the simulation below.

## What runs from source

| Component | Implementation | Remaining dependency |
|---|---|---|
| Gait inference | Rust `go1-policy`, 50 Hz target | [MIT-licensed Walk These Ways weights](../models/README.md) |
| Joint targets, watchdogs, fault latching | Rust `go1-core`, 500 Hz target | Standard OS libraries and the Rust libc crate |
| Wire records and battery decoding | Rust `go1-proto` | Rust standard library |
| Simulated motor board | [Python adapter](../sim/sim_mcu.py) | MuJoCo, NumPy and the Go1 Menagerie model |
| Physical joint and battery electronics | Unitree board and pack | Firmware outside this repository |
| Physical camera acquisition | Stock Nano processes feed diagnostic adapters | Vendor acquisition still in service. [Standalone stereo](perception.md) passed replay tests on three Nanos. |

The repository's [MIT license](../LICENSE) covers the project code.
External firmware, model assets and dependencies retain their own licenses.
The Pi controller and policy do not link the Unitree SDK. A firmware
replacement, a hardware release and a validated automatic shutdown system
are still outstanding. See the simulation benchmarks below.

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

## Simulation benchmarks

### Full-rate regression on the Mac

The policy now checks the simulation lock before loading the model. The
loader bounds file and layer sizes and converts weights directly into half
precision. ARM64 inference shares activation loads across four output rows
while retaining the accumulation order within each row. A comparison with
commit 6ef9a5e on 500 synthetic steps for each of four gaits produced
24,000 bit-identical joint targets. This comparison covers inference given
the same input history. The stance and stopping behavior changed separately.

For the final paired benchmark, run each release binary's `bench` command
ten times in alternating order. Each invocation warms up for 50 steps and
times 1,000. The table shows medians across invocations. Peak resident
memory comes from macOS `/usr/bin/time -l`.

| Metric | 6ef9a5e | Updated |
| --- | ---: | ---: |
| Median step | 110 µs | 66 µs |
| 99th percentile step | 178.5 µs | 90 µs |
| Peak resident memory | 17,040 KiB | 12,272 KiB |

Occasional scheduler stalls remain possible. An earlier development run
included an 18.69 ms step. The policy rejects targets that miss the 20 ms
cycle deadline. It also checks telemetry age before draining the socket
and rejects invalid, replayed or faulted intermediate packets. A software
watchdog cannot guarantee a timely response if the process is suspended.

The simulation runner now defaults to zero velocity. It still stands and
lies down in the simulator. Zero velocity holds a fixed stance. For a
normal transition out of a moving gait, allow 0.6 seconds of active foot
placement before blending to stance over 0.4 seconds. Fault stops bypass
this sequence. Switching directly to a static pose caused a tilt fault at
a 1 m/s request. A separate 100 Hz feedback experiment also triggered a
tilt fault at a 2 m/s request. Both changes were rejected.

With 500 Hz feedback and 50 Hz policy updates, all six final MuJoCo cases
finished without a fault. The stationary excursion was 6.3 mm during the
two-second measurement window. The 20 mm test threshold is a regression
check for this scene. The 2 m/s request achieved 1.52 m/s forward with
0.13 m/s lateral drift. The turning case also translated. Neither result
is suitable for estimating real-world clearance or stopping distance.

### Offline performance checks

Five alternating release benchmark runs on the Mac against c98e0f3,
using the same example harnesses in both builds. Values are medians
of per-run batch medians. Reproduce with Cargo's release profile.

| Workload | Before | After |
| --- | ---: | ---: |
| Full LowCmd encoding | 1185 ns | 249 ns |
| Stationary 80 by 80 map, 64 points | 4683 ns | 170 ns |
| Stationary 80 by 80 map, 6400 points | 17781 ns | 16122 ns |

```sh
cargo run --offline --release -p go1-proto --example bench_encode
cargo run --offline --release -p go1-terrain --example bench_map
```

The checksum tables cost 7 KiB more static storage. Small scans use a
bounded list of 128 cell indices on the stack. The terrain benchmark
includes recentering at an unchanged origin. Neither benchmark measures
Pi timing or full-loop latency. In non-real-time MuJoCo the stationary
run had 9.5 mm excursion and a worst reported wake delay of 6.823 ms.
The 0.3 m/s run averaged 0.28 m/s forward and 0.03 m/s lateral.

## Pi timing, release 47d39de

Installed the simulation-locked ARM64 release from 47d39de at
`/home/pi/go1/go1-core` and `/home/pi/go1/go1-policy`. The previous binaries
are backed up with execution disabled in `/home/pi/go1-pre-47d39de.wkcVJaq2`.
The copy under `/home/pi/go1/releases/47d39de` includes the checksums,
comparison binaries, depth pipe, passive decoder and fault harness.
The policy weights and both startup lists were unchanged. The terrain
code is available for offline use and has no live sensor feed.

### Timing on the Pi

Cross-compiled with cargo-zigbuild for aarch64-unknown-linux-gnu.2.27,
release profile. Both revisions used the same bench_encode and bench_map
examples from 47d39de. Six rounds alternated which revision ran first on
CPU 2 at a sampled 1.5 GHz. Each value is the median of six batch medians.
The 80 by 80 map benchmark includes recentering at an unchanged origin.
The timing service had a private network and allowed only Unix sockets.

| Workload | c98e0f3 | 47d39de | Speedup |
| --- | ---: | ---: | ---: |
| Encode 614 bytes | 4.113 µs | 1.233 µs | 3.34× |
| Map 64 points | 29.467 µs | 1.887 µs | 15.62× |
| Map 6,400 points | 186.666 µs | 175.903 µs | 1.06× |

The installed policy code had a median step of 1.632 ms across six
1,000-step benchmarks after warmup. The median of the six p99 values
was 1.744 ms and the slowest step was 1.882 ms. The post-install check
gave 1.636 ms median. No policy speedup is attributed to this patch.
The Pi reported throttling flags of zero before and after the benchmark.

### Isolation and checks

The fault and loop tests used private network namespaces with loopback
only. All 25 fault tests passed. The separate 16-second passive run used a
simulated board on CPU 2 and core on CPU 3 with locked memory and FIFO 80.
All 7,996 received frames had zero torque and gains. Three five-second
windows reported 500 Hz, worst wake delays of 21, 24 and 21 µs, and zero
delays over 200 µs in 7,500 ticks. This measures scheduler wake delay
under this workload only. It cannot establish physical response time.

The installed core and policy run and serve modes refused startup without
simulation settings (exit 78). No controller was left running and no live
motion command was sent.

## Pi mapping and policy comparison

The stock readers and obstacle inputs remained live. No physical motion test
was performed. Candidate binaries are staged under ~/go1/replay-v2/candidate
on the Pi. The installed control and policy binaries and startup lists were
left unchanged. The control builds require simulation and loopback.

### Live input

deploy/stereo/live_compare.py subscribes to the aligned front cloud and
renders the nearest eligible point on each ray using the front mounting
translation. It uses a 232 by 200 image, 110 px focal length and axial
depth from 200 to 1000 mm. It publishes nothing. Run it from the Pi
replay-v2 directory with ROS Kinetic, NumPy, cloud_check.py and terrain.py
on the import path and OPENBLAS_NUM_THREADS=1. It expects front_map,
../releases/cloud-check-v3/cloud_map and candidate/examples/cloud_map.
Use an external timeout to bound a blocked worker.

All 158 frames in the 15 s three-worker run produced identical nonempty
grids. No input rejects were recorded. Median coverage was 139 pixels
and 78 cells. Timing includes conversion from the rendered depth image
and the worker round trip, excluding rasterization and ROS transport.

| Pi path | Median ms | p95 ms |
| --- | ---: | ---: |
| Original XYZ mapper | 1.544 | 3.278 |
| Revised XYZ mapper | 1.457 | 2.933 |
| Native depth mapper | 0.560 | 1.658 |

Workers ran in fixed order. The small XYZ difference could reflect cache
effects. The comparison only covers sparse filtered returns, with no
physical reference, raw stereo acquisition or evidence of safe clearance.

### Compute and control

The Pi benchmark ran under a transient unprivileged systemd service with
PrivateNetwork and PrivateDevices enabled. Only loopback was present in
/proc/net/dev. The old and candidate policies ran on CPU 2 in order A B
B A A B. Each run included 50 warmup steps and 1000 timed steps on fixed
sensor input. Values below are medians of the three runs per binary.

| Policy step | Installed | Candidate |
| --- | ---: | ---: |
| Median | 1646 µs | 1257 µs |
| p99 | 1815 µs | 1540 µs |

Streaming history alone gave no reliable gain. Packing ARM64 weights
in four-row blocks reduced median step time by 24%. The model, control
limits and reduction order are unchanged. A slower alternative to modulo
indexing was discarded. Terrain insertion stayed near 1.88 µs for 64
points and 176 µs for 6400 points. Grid serialization now walks contiguous
row segments. The installed uncached packet encoder took 1.232 µs median.

Both isolated 16 s control tests used a fake board on CPU 2, the passive
loop on CPU 3, locked memory and FIFO 80. Each produced 8001 frames with
zero torque and gains. All three full five-second intervals per run
reported 500 Hz and zero delays over 200 µs. Worst wake delays were 27 µs
installed and 32 µs candidate. Caching exact passive and brake packets
avoids repeated encoding. No scheduling gain was established. The Pi
passed 17 candidate Rust tests and 25 fault tests. Throttling flags were
zero before and after the checks.

The front Nano's wsaudio main thread averaged about 98% of one core
since launch, with no connected clients observed at inspection. The
audio listener was left running to preserve functionality. A point-in-time
observation cannot establish whether the audio service is needed later.

## Architecture

Four layers. Each lower layer is faster, simpler and has the last word on safety.

```
 Mac / cloud        go1-agent          vision-language model, 0.2-1 Hz: "what to do"
      |  HTTP
 Nano .15           go1d               command API, limits, 200 Hz        (Unitree gaits)
                    policy runner      learned gait, 50 Hz                (simulation)
      |  UDP, fixed binary packets, 248 bytes down / 200 bytes up
 Pi .161            go1-core           500 Hz, real-time, safety layer    (joint level)
      |  UDP LowCmd / LowState
 MCU .10            motor board        motor current loops
```

In the [terrain experiment](training.md), simulated depth feeds the Rust height map and a separate PPO policy. The deployed walking policy has no depth input.

The historical hardware architecture had two mutually exclusive control paths. Both remain disabled in this checkout.

- **Unitree gaits**: `go1d` talks to Unitree's `Legged_sport` on the Pi. Walk, turn, built-in tricks.
- **Joint level**: `go1-core` talks to the motor board. `Legged_sport` must be stopped. This is the path for learned policies (jumps, steps).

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
| `POST /jump` | `{"height":0.15,"length":0.3}`; one jump from standing, 0.06-0.20 m high, 0-0.6 m long; policy backend only |
| `POST /lie_down` | Lie down, then motors off |
| `POST /passive` | Return to the passive goal. The historical sport backend still transmits IDLE |

The API stop endpoint can request a standing posture. It cannot provide
independent emergency stopping. For offline packet analysis see
[battery usage and packet replay](battery.md).

## go1-agent: see and drive

`go1-agent` is the slow "thinking" layer. Each step it reads the state and one camera image from `go1d`, a vision-language model (Claude, through the official Rust SDK) selects one bounded action (`move`, `stand`, `lie_down`, `finish`), `go1d` does it, and the agent looks again. One action per look. `go1d` keeps the speed and time limits; the agent adds a step limit and sends `/stop` when its loop ends.

```sh
ant auth login            # or set ANTHROPIC_API_KEY
GO1_SIM=1 GO1_API=127.0.0.1:8017 GO1_API_TOKEN=... go1-agent "walk to the red rug and stop in front of it"
```

To try it with no robot, start the daemon in simulation (state follows the commands, the camera returns one fixed JPEG):

```sh
GO1_SIM=1 GO1_SIM_IMAGE=some.jpg GO1_LISTEN=127.0.0.1:8017 go1d
```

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
