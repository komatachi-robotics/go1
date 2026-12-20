# go1

Full control of a Unitree Go1 (Air, Pro, Edu) from your own software. By Komatachi Robotics.

The Go1 is a discontinued robot with old onboard computers and a closed controller. This repository has the tools and the notes that open it: a control daemon in Rust, a ROS 2 Humble setup, camera access, and network setup for remote work.

**Status: early.** See "What is tested" below. Use it at your own risk; a legged robot can fall and break.

## Contents

| Path | What it is |
|---|---|
| `go1d/` | Control daemon in Rust. It speaks the Unitree high-level UDP protocol and serves a bounded HTTP API. One 600 KB binary, about 0.6 MB RAM and 1.5% CPU on a Jetson Nano. No ROS, no Docker. |
| `ros2/` | ROS 2 Humble image with the community driver `snt-arg/unitree_ros`, plus a CRC relay that makes it work on Air/Pro robots. |
| `robot/` | Python version of the HTTP API on top of ROS 2, and the camera agent for the Jetson Nanos. |
| `pi/` | Network setup for the robot's Raspberry Pi: internet uplink through the Ethernet port, and Wi-Fi client mode. |
| `tools/` | Small Python scripts to read state, measure battery current, and test command acceptance. They use `free-dog-sdk`. |
| `docs/robot-notes.md` | What we learned about the robot: network map, protocol, cameras, traps. |

## The main finding: Air and Pro robots need the "encrypted" CRC

A Go1 Air or Pro answers state requests from the official SDK, so the link looks correct, but it **ignores motion commands** that have the normal CRC. It accepts them when the CRC has Unitree's "encrypted" form (XOR with a constant, then a byte rotation). An Edu robot accepts both.

`go1d` always sends the encrypted form. For the ROS 2 driver, `ros2/crc_proxy.py` rewrites the CRC between the driver and the robot.

## go1d

```
cd go1d
cargo test
cargo install cargo-zigbuild        # once; needs zig
cargo zigbuild --release --target aarch64-unknown-linux-gnu.2.27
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

Settings are environment variables: `GO1_ROBOT` (default `192.168.123.161:8082`), `GO1_LISTEN` (default `0.0.0.0:8000`), `GO1_API_TOKEN`, `GO1_CAMERAS`.

**The robot serves one client at a time.** While one program talks to port 8082, all others get no answer. Run one daemon and let everything else use its API.

## What is tested

On a Go1 Pro, firmware 0.1.9 / 0.1.39:

| Item | State |
|---|---|
| ROS 2 driver + CRC relay: stand, walk, lie down, odometry, IMU, battery | Tested, on a Mac and on the robot's Nano |
| Python API on ROS 2: state, camera, move, limits, token | Tested |
| Front camera frames with GStreamer | Tested |
| `go1d`: state decode (including joints), token, limits, guards | Tested on the robot |
| `go1d`: stand, move, lie down | **Not tested yet** |
| Low-level joint control | Not started |

## Safety

- Give the robot free floor. The ROS 2 driver stands the robot up when it starts and lies it down when it stops.
- Test low-level control only with the robot hung up or lying down.
- The default passwords of the robot are public. Do not put the robot on a network you do not trust.

## Not included

This repository has no Unitree code. The ROS 2 image installs `ros-humble-unitree-ros` from the ROS package index.

## Licence

MIT.
