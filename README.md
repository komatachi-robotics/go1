# go1

Open-source control software for the Unitree Go1, in Rust, by Komatachi Robotics.
It replaces the Unitree programs on the robot's computers, one at a time.
The firmware inside the motor board and the battery stays; we use its protocol.

**Now:** walking, the joint loop and battery decoding run in simulation. The
binaries accept only local simulation endpoints. See [status](docs/status.md).

## Quick start

```sh
make setup      # Python environment and the MuJoCo Go1 model
make check      # all tests
make bench      # walk in simulation and print the scoreboard
make train      # train a walking policy on this computer
make arm        # binaries for the robot's computers
```

You need Rust and Python 3. `make arm` also needs zig and cargo-zigbuild.

## Layout

| Path | Contents |
|---|---|
| `crates/go1-core` | 500 Hz real-time joint loop and safety layer |
| `crates/go1-policy` | Learned walking policy, 50 Hz, no PyTorch |
| `crates/go1-terrain` | Height map from depth |
| `crates/go1-cam` | Camera images over HTTP |
| `crates/go1-marker` | Finds a printed marker in a camera image |
| `crates/go1-start` | Starts our controller at power-on |
| `crates/go1-face` | Face lights and speaker |
| `cameras/` | Stereo reader for the five cameras |
| `crates/go1-proto` | Wire formats: joints, battery, high level, CRC |
| `crates/go1d`, `crates/go1ctl` | HTTP control daemon and its command line |
| `crates/go1-agent` | See-and-drive loop with a vision-language model |
| `crates/go1-low` | `go1-watch`: battery, remote and joints. `go1-low`: joint test tool |
| `crates/go1-relay` | CRC relay for the ROS 2 driver |
| `sim/` | Simulated motor board, training, benchmarks |
| `models/` | Released policies |
| `deploy/` | Services, network setup, updates, stereo programs for the robot |
| `tests/` | Fault, lockout and replay tests |
| `tools/` | Offline analysis of captures and recordings |
| `ros2/` | ROS 2 Humble image and the first HTTP API |

## Documentation

- [Control](docs/control.md): architecture, simulation, API, timing
- [Perception](docs/perception.md): cameras, stereo, height maps
- [Battery](docs/battery.md): telemetry and usage meter
- [Training](docs/training.md): policies and jumps
- [Missions](docs/mission.md): position, go and return, orders over bad radio
- [AI agent](docs/agent.md): talk to the robot, an agent sees, answers and walks with it
- [Hardware](docs/hardware.md): network map, protocol, cameras, traps
- [Updates](docs/updates.md): diagnostics, updates and rollback on the robot

## Licence

MIT. This repository has no Unitree code. The policy weights have their own
[MIT licence](models/WTW-LICENSE).
