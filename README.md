# go1

Full control of a Unitree Go1 (Air, Pro, Edu) from your own software. By Komatachi Robotics.

The Go1 is a discontinued robot with old onboard computers and a closed controller. This repository has the tools and the notes that open it: a control daemon in Rust, a ROS 2 Humble setup, camera access, and network setup for remote work.

**Status: early.** See "What is tested" below. Use it at your own risk; a legged robot can fall and break.

## Contents

| Path | What it is |
|---|---|
| `crates/go1-proto` | The Unitree high-level wire format in Rust, no dependencies: commands, state decode, the CRC. |
| `crates/go1d` | Control daemon. It speaks the UDP protocol and serves a bounded HTTP API. One 600 KB binary, about 0.6 MB RAM and 1.5% CPU on a Jetson Nano. No ROS, no Docker. |
| `crates/go1ctl` | Command-line client for the `go1d` API. |
| `crates/go1-relay` | UDP relay that lets clients of the official SDK (the ROS 2 driver) control an Air/Pro robot. |
| `ros2/` | ROS 2 Humble image with the community driver `snt-arg/unitree_ros` behind `go1-relay`. For Nav2, SLAM and other ROS work. |
| `robot/` | Camera agent for the Jetson Nanos, and the first HTTP API (Python on ROS 2), kept until `go1d` motion is tested. |
| `pi/` | Network setup for the robot's Raspberry Pi: internet uplink through the Ethernet port, and Wi-Fi client mode. |
| `tools/` | Protocol acceptance test in Python (uses `free-dog-sdk`). |
| `docs/robot-notes.md` | What we learned about the robot: network map, protocol, cameras, traps. |

## The main finding: Air and Pro robots need the "encrypted" CRC

A Go1 Air or Pro answers state requests from the official SDK, so the link looks correct, but it **ignores motion commands** that have the normal CRC. It accepts them when the CRC has Unitree's "encrypted" form (XOR with a constant, then a byte rotation). An Edu robot accepts both.

`go1d` always sends the encrypted form. For the ROS 2 driver, `go1-relay` rewrites the CRC between the driver and the robot.

## go1d

```
make test
make arm          # needs zig and: cargo install cargo-zigbuild
scp target/aarch64-unknown-linux-gnu/release/go1d unitree@192.168.123.15:
```

Run on the robot:

```
GO1_API_TOKEN=<secret> GO1_CAMERAS="face=http://192.168.123.13:8780/face.jpg" ./go1d
```

| Endpoint | Function |
|---|---|
| `GET /state` | Battery, pose, speed, IMU, joints, foot force, obstacle ranges |
| `GET /camera/{name}.jpg` | Newest frame from a camera agent |
| `POST /stand` | Stand up and hold |
| `POST /move` | `{"vx":0.2,"vy":0,"yaw":0,"duration":1.5}`; limited speed and duration; stops by itself |
| `POST /stop` | Stop a move; does not make a lying robot stand up |
| `POST /lie_down` | Lie down, then motors off |
| `POST /passive` | Send no motion commands; read state only |

The daemon is passive at start. It moves nothing until a request tells it to.

From a shell: `go1ctl state`, `go1ctl stand`, `go1ctl move 0.2 0 0 1.5`, `go1ctl camera face out.jpg`.

Settings are environment variables: `GO1_ROBOT` (default `192.168.123.161:8082`), `GO1_LISTEN` (default `0.0.0.0:8000`), `GO1_API_TOKEN`, `GO1_CAMERAS`.

**The robot serves one client at a time.** While one program talks to port 8082, all others get no answer. Run one daemon and let everything else use its API.

## go1-agent: see and drive

`go1-agent` is the slow "thinking" layer. Each step it reads the state and one camera image from `go1d`, a vision-language model (Claude, through the official Rust SDK) selects one bounded action (`move`, `stand`, `lie_down`, `finish`), `go1d` does it, and the agent looks again. One action per look. `go1d` keeps the speed and time limits; the agent adds a step limit and sends `/stop` when its loop ends.

```sh
ant auth login            # or set ANTHROPIC_API_KEY
GO1_API=192.168.123.15:8000 GO1_API_TOKEN=... go1-agent "walk to the red rug and stop in front of it"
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
| Front camera frames with GStreamer | Tested |
| `go1d` + `go1ctl`: state decode (including joints), token, limits, guards | Tested on the robot |
| `go1-relay`: state passes through; CRC rewrite checked by unit test | Tested without motion |
| `go1d`: stand, move, lie down | **Not tested yet** |
| `go1d` simulation mode with `go1ctl`: stand, move, turn, camera, lie down, guards | Tested (no robot) |
| `LowCmd` encoder: equal to free-dog-sdk bytes, limits | Unit tests |
| `go1-agent` against the model and the robot | **Not tested yet** |
| Low-level link on a Go1 Pro: `LowState` decode (820-byte packet), one-joint position control of hip, thigh and calf with `go1-low` (robot on a stand, `Legged_sport` stopped) | Tested on the robot |
| Low-level control of all 12 joints, a locomotion policy | **Not tested yet** |

## Safety

- Give the robot free floor. The ROS 2 driver stands the robot up when it starts and lies it down when it stops.
- Test low-level control only with the robot hung up or lying down.
- The default passwords of the robot are public. Do not put the robot on a network you do not trust.

## Not included

This repository has no Unitree code. The ROS 2 image installs `ros-humble-unitree-ros` from the ROS package index.

## Licence

MIT.
