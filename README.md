# go1

**Hardware locked out after a startup collision.** Keep the robot powered off. This checkout supports simulation only. Read the [incident and release criteria](docs/incident-lockout.md). Existing installations can still move on boot.

Full control of a Unitree Go1 (Air, Pro, Edu) from your own software. By Komatachi Robotics.

The Go1 is a discontinued robot with old onboard computers and a closed controller. This repository has the tools and the notes that open it: a control daemon in Rust, a ROS 2 Humble setup, camera access, and network setup for remote work.

**Status: early.** See "What is tested" below. Use it at your own risk; a legged robot can fall and break.

## Contents

| Path | What it is |
|---|---|
| `crates/go1-proto` | The Unitree wire formats in Rust, no dependencies: high level (walk commands), low level (joints), the CRC, and the `go1-core` link format. |
| `crates/go1d` | Control daemon. It speaks the UDP protocol and serves a bounded HTTP API. One 600 KB binary, about 0.6 MB RAM and 1.5% CPU on a Jetson Nano. No ROS, no Docker. |
| `crates/go1ctl` | Command-line client for the `go1d` API. |
| `crates/go1-core` | Real-time joint loop for the Pi: 500 Hz motor link with the safety layer between a policy and the motors. |
| `crates/go1-low` | Joint-level test tool: probe the motor link, swing one joint, directly or through `go1-core`. |
| `crates/go1-terrain` | Robot-centred height map from depth points. |
| `crates/go1-agent` | See-and-drive loop with a vision-language model. |
| `crates/go1-cam` | All five cameras as JPEG over HTTP, read from Unitree's shared memory, so obstacle detection keeps running. |
| `crates/go1-relay` | UDP relay that lets clients of the official SDK (the ROS 2 driver) control an Air/Pro robot. |
| `ros2/` | ROS 2 Humble image with the community driver `snt-arg/unitree_ros` behind `go1-relay`. For Nav2, SLAM and other ROS work. |
| `robot/` | `go1-trim`: boot service that stops unused Unitree programs. The first HTTP API (Python on ROS 2), kept until `go1d` motion is tested. |
| `pi/` | `sport_off.sh` stops Unitree's controller before joint-level control (a reboot restores it). Network setup for the robot's Raspberry Pi: internet uplink through the Ethernet port, and Wi-Fi client mode. |
| `tools/` | Protocol acceptance test in Python (uses `free-dog-sdk`). |
| `docs/robot-notes.md` | What we learned about the robot: network map, protocol, cameras, traps. |

## Architecture

Four layers. Each lower layer is faster, simpler and has the last word on safety.

```
 Mac / cloud        go1-agent          vision-language model, 0.2-1 Hz: "what to do"
      |  HTTP
 Nano .15           go1d               command API, limits, 200 Hz        (Unitree gaits)
                    policy runner      learned gait, 50 Hz                (planned)
      |  UDP, fixed binary packets, 248 bytes down / 200 bytes up
 Pi .161            go1-core           500 Hz, real-time, safety layer    (joint level)
      |  UDP LowCmd / LowState
 MCU .10            motor board        motor current loops
```

In the [terrain experiment](docs/terrain-training.md), simulated depth feeds the Rust height map and a separate PPO policy. The deployed walking policy has no depth input.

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

## The main finding: Air and Pro robots need the "encrypted" CRC

A Go1 Air or Pro answers state requests from the official SDK, so the link looks correct, but it **ignores motion commands** that have the normal CRC. It accepts them when the CRC has Unitree's "encrypted" form (XOR with a constant, then a byte rotation). An Edu robot accepts both.

`go1d` always sends the encrypted form. For the ROS 2 driver, `go1-relay` rewrites the CRC between the driver and the robot.

## go1d simulation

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
| `POST /lie_down` | Lie down, then motors off |
| `POST /passive` | Return to the passive goal. The historical sport backend still transmits IDLE |

The API stop endpoint can request a standing posture. It cannot provide
independent emergency stopping. For offline packet analysis see
[receive-only diagnostics](docs/incident-lockout.md).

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

## Low-level joint protocol

`go1_proto::low` has the joint-level command (`LowCmd`: angle, velocity, torque, Kp, Kd for 12 joints, UDP `192.168.123.10:8007`) and the state decoder. This is the base for learned locomotion policies (jumps, steps, rough ground). The encoder clamps torque and gains and replaces non-finite numbers with zero. Unitree's own controller must be out of the loop when you use it.

## What is tested

On a Go1 Pro, firmware 0.1.9 / 0.1.39:

| Item | State |
|---|---|
| ROS 2 driver + CRC relay: stand, walk, lie down, odometry, IMU, battery | Tested, on a Mac and on the robot's Nano |
| Python API on ROS 2: state, camera, move, limits, token | Tested |
| `go1-cam`: all five cameras, with Unitree's point cloud still at 10.6 Hz | Tested on the robot |
| `go1d` + `go1ctl`: state decode (including joints), token, limits, guards | Tested on the robot |
| `go1-relay`: state passes through; CRC rewrite checked by unit test | Tested without motion |
| `go1d`: stand, walk 0.2 m/s for 2 s (odometry 0.49 m), turn 0.4 rad/s for 2 s (odometry 30°, commanded 46°), lie down | Tested on the floor |
| `go1-policy`: learned walking policy (walk-these-ways) in pure Rust, no PyTorch; half-float NEON kernel; trot, pronk (hop), pace, bound | Equal to PyTorch (exporter: exact; runtime: within 1 %, median 0.04 %). Step time on the Pi's isolated core: 3.4 ms median, 4.9 ms worst (float32: 5.9 / 8.2 ms); budget 20 ms. MuJoCo, real go1-core + go1-policy against a simulated motor board (`tools/sim_test.sh`): stand-up from lying, trot 1.0 → 0.83 m/s, 2.0 → 1.58 m/s, turn 1.0 → 0.55 rad/s, pronk 0.3 → 0.23 m/s, bound 0.5 → 0.53 m/s, pace 0.3 → 0.36 m/s, no falls; 0.1-0.25 m/s drift to the left in every run. Robot, on the stand with legs hanging: stand pose, policy at zero speed 3 s, back; no fault; policy worst step 2.55 ms (FIFO 70, core 2), go1-core worst wake-up 51 µs. Floor: stand-up from lying, trot 0.3 m/s for 3 s, lie down; no fault, max tilt 0.26 rad, policy worst step 2.58 ms; drifted off the straight line. Then IMU heading hold (on by default), in simulation: side drift 0.07-0.25 → 0.01-0.04 m/s at all gaits; yaw capped at the trained ±1 rad/s (1.5 turned the wrong way) |
| `go1d` policy backend (`GO1_BACKEND=policy`) → `go1-policy serve` (state machine: passive, standing up, standing, walking, lying down, stopped; binary 50 Hz link `go1_proto::policy`) | Simulation end to end through HTTP: move refused while lying, stand, trot 0.5 m/s (0.9 m in 2 s), pronk, turn, bad gait and yaw 1.5 refused, lie down; **not yet on the robot** |
| `go1d` gaits on the floor: trot 0.3 m/s 1.5 s (0.51 m), stair gait with +4 cm foot lift 0.2 m/s 2 s (0.27 m), body -8 cm (measured -6.4 cm) and +3 cm (measured +1.3 cm), fast trot 0.6 m/s for 1 s (reached 0.31 m/s, 0.38 m) | Tested on the floor; foot lift height not measured; fast trot needs longer runs to reach speed |
| `go1d` simulation mode with `go1ctl`: stand, move, turn, camera, lie down, guards | Tested (no robot) |
| `LowCmd` encoder: equal to free-dog-sdk bytes, limits | Unit tests |
| `go1-agent` against the model and the robot | **Not tested yet** |
| Low-level link on a Go1 Pro: `LowState` decode (820-byte packet), one-joint position control of hip, thigh and calf with `go1-low` (robot on a stand, `Legged_sport` stopped) | Tested on the robot |
| `go1-core` on the Pi: real-time timing, one-joint swings from a 50 Hz client on the Mac, brake 100 ms after the last target | Tested on the robot (on a stand) |
| `go1-core` safety layer: limits, soft start, timeouts, latched faults | Unit tests |
| `go1-terrain` height map | Unit tests and simulated depth projection (see terrain experiment) |
| `go1-core`, all 12 joints on a stand: to a stand pose in 3 s, hold 3 s, back, brake. Pose within 0.22 rad (calves sag under their own weight at Kp 30), highest torque 7.8 N.m, no fault, worst wake-up 42 us | Tested on the robot |
| Locomotion | Walk-these-ways tested on the floor. Terrain PPO tested only in simulation. |

## Safety

- Give the robot free floor. The ROS 2 driver stands the robot up when it starts and lies it down when it stops.
- Test low-level control only with the robot hung up or lying down.
- The default passwords of the robot are public. Do not put the robot on a network you do not trust.

## Not included

This repository has no Unitree code. The ROS 2 image installs `ros-humble-unitree-ros` from the ROS package index.

## Licence

MIT.
