# go1

**Open-source software for the Unitree Go1 robot dog.** It replaces Unitree's programs on the robot's computers with
code you can read, change and test. Written in Rust, by Komatachi Robotics.

![Simulated Go1 with a load on its back crosses a trench; the station with a marker is ahead](docs/pictures/delivery.jpg)

*Simulation: the robot carries 2 kg over broken ground to a station, finds the marker there, and comes back.*

## What it does

| | In simulation | On a real Go1 Pro |
|---|---|---|
| Stand, walk, turn | yes | yes, with our own `walk.bin`: 1 m trips at 0.25 m/s |
| Tricks: wave a paw, push-ups, twist, roll, party, bow and more | yes | yes |
| Stand on two diagonal legs, the other two up | yes | not yet |
| Jump | yes, up to 30 cm high | yes, about 9 cm high |
| Get up after a fall | yes | not yet |
| Go to a point and return | yes, around obstacles | yes, 1 m on a flat floor |
| Carry 2 kg over craters, blocks and a trench | yes | not yet |
| Stop at a marker, 5 to 8 cm from the wanted place | yes | not yet |
| Depth from all five cameras, live height map | yes | yes |
| Battery, joints, face lights, speaker | yes | yes |
| Talk with an AI agent that sees through the cameras | yes | yes, without movement |
| Start at power-on, update with a way back | yes | yes; the way back only in simulation |

Every claim with its numbers: [status](docs/status.md).

## Try it without a robot

You need a Mac or Linux computer, [Rust](https://rustup.rs) and Python 3.

```sh
git clone https://github.com/komatachi-robotics/go1 && cd go1
make setup      # Python environment and the MuJoCo model of the Go1
make drive      # open http://127.0.0.1:8000 and drive with W A S D
```

The same programs run here as on the robot. Only the motor board is simulated.

| Drive in the browser | Over broken ground |
|---|---|
| <img src="docs/pictures/control-page.jpg" width="380" alt="Control page: picture of the robot, buttons and two control pads"> | <img src="docs/pictures/walk.gif" width="480" alt="Simulated robot walks over a trench with a load"> |

More commands: `make check` runs all tests, `make bench` measures walking, `make train` trains a new walking policy on your computer.

## How it works

```mermaid
flowchart TB
  you(["You: browser, command line, remote or voice"]) --> go1d
  agent["AI agent on another computer"] --> body["go1-body<br/>skills for the agent"] --> go1d
  cams["Five stereo cameras<br/>depth on three Jetson Nanos"] --> go1d
  subgraph pi["Raspberry Pi in the robot"]
    go1d["go1d<br/>orders, routes, height map"] --> policy["go1-policy<br/>learned walking, 50 Hz"] --> core["go1-core<br/>joint loop and limits, 500 Hz"]
    body
  end
  core <--> board["Unitree motor board<br/>motors, IMU, battery"]
```

Each layer works without the one above it. If orders stop, the robot stops; if a joint goes over its limit, `go1-core`
stops it, whatever the policy says. The network and the AI agent are never part of the balance.

The firmware in the motor board and the battery is still Unitree's. We speak its protocol.

![Simulated Go1 with its load at the station in front of the printed marker](docs/pictures/station.jpg)

## On a robot

Read [hardware](docs/hardware.md) first, then [control](docs/control.md#on-the-robot). `make arm` builds the programs
(needs zig and cargo-zigbuild). `python tools/robot.py look` only reads the robot and gives the motors no permission.

## Find your way

| You want to | Read | Code |
|---|---|---|
| control the robot, use the HTTP API | [Control](docs/control.md) | `crates/go1d`, `go1ctl`, `go1-core`, `go1-policy` |
| send it to a point and back, over bad radio | [Missions](docs/mission.md) | `crates/go1-nav`, `go1-link`, `go1-marker` |
| use the cameras and depth | [Perception](docs/perception.md) | `cameras/`, `crates/go1-cam`, `go1-terrain` |
| talk to it, connect an AI agent | [AI agent](docs/agent.md) | `crates/go1-voice`, `go1-body`, `go1-face`, `tools/wake` |
| train walking and jumping | [Training](docs/training.md) | `sim/`, `models/` |
| read the battery | [Battery](docs/battery.md) | `crates/go1-proto` |
| know the network, packets and traps | [Hardware](docs/hardware.md) | `crates/go1-proto` |
| install, start at power-on, update | [Updates](docs/updates.md) | `deploy/`, `crates/go1-start` |

Tests are in `tests/` and `sim/check_*.py`.

## Help

Found an error, or tried it on another Go1? [Open an issue](https://github.com/komatachi-robotics/go1/issues) with
your model, firmware version and what happened. For a change, run `make check` and send a pull request.

## Licence

[MIT](LICENSE). No Unitree code is in this repository. The `wtw.bin` policy weights have their own
[MIT licence](models/WTW-LICENSE). The pictures show the Go1 model of
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/main/unitree_go1).
