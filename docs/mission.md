# Missions

Go to a point, deliver, come back. Everything below runs in simulation. **Not yet on the robot.**

## Position without GPS

`go1-nav` computes speed and position 500 times per second from the joint angles, joint torques and the IMU. A
foot that carries weight does not move, so the body moves against it. No GPS and no camera is needed. In
`sim/check_mission.py` the position was 11 cm wrong after 3 m, and grows with distance. On the robot the
heading of the IMU also drifts. Cameras must correct both on long ways: open work.

## Go and return

```sh
go1ctl stand
go1ctl goto 3 1            # metres from the start pose: x forward, y left
go1ctl return              # back along the way it came, without loops
go1ctl stop
```

`POST /goto` also takes `{"points": [[x, y], ...], "speed": 0.5}`. The mission runs in `go1d` on the robot. When
the robot does not move for 6 s it stops and reports `stuck`.

## Around obstacles and trenches

With `GO1_POINTS_LISTEN` set, `go1d` takes ground points from a camera (`crates/go1-proto/src/points.rs`), builds a
12 m height map around the robot, and plans a way 5 times per second.

- A step higher or deeper than `GO1_MAX_STEP` (0.08 m) is blocked, with room for the body.
- Ground that the camera should see but does not is a hole. The edge of a trench hides its bottom.
- The legs measure height with a drift of up to 3 cm per second. Each picture is compared with the map, which removes it.
- The legs measure distance 1 to 3 % too long, checked in simulation with two gaits. A swinging leg needs torque that looks
  like weight, so a foot that disagrees with the expected speed counts less.
- `GO1_RECORD=<file>` on `go1-policy serve` records every state. `cargo run --release -p go1-nav --example replay` computes the
  way from it again. `tools/robot.py` records each test on the robot.
- No picture for 0.6 s: the robot waits. After 5 s the mission ends as `blind`; without any way, as `blocked`.
- Without `GO1_POINTS_LISTEN` the robot walks straight and sees nothing.

`sim/check_field.py`: a trench 0.6 m wide and deep, a wall and low rubble, 2 kg on the back, and a simulated
stereo camera with 2 m range and noise. The target is 6 m away. Five of five runs went there and back: 9 to 10 m each
way in 21 to 24 s, 29 to 31 cm from the target and 11 to 12 cm from the start after the return.

The trench is walked around, not crossed. The real cameras send these points since 2026-12-24 ([perception](perception.md)). The robot has not walked with them yet.

## Orders over bad radio

No radio is immune to jamming. `go1-link` makes the robot need very little of it.

- One order is one packet of at most 64 bytes. A mission needs one order.
- Each packet goes out on every path at once: Wi-Fi or cable (`udp:`) and serial radios (`serial:`). It is
  repeated until the robot confirms it.
- Packets are encrypted and signed (ChaCha20-Poly1305, shared key). Changed, foreign and repeated packets are refused.
- The operator can set a silence time. If the robot hears nothing for that long, it comes back alone.

```sh
go1-link key go1.key                                    # copy the file to both sides, by hand
go1-link robot go1.key udp:0.0.0.0:8020 serial:/dev/ttyUSB0:57600
go1-link operator go1.key udp:ROBOT:8020 serial:/dev/ttyUSB0:57600 -- goto 120 -8 0.5 600
```

`sim/check_link.py`: one path dead, the other loses 90 % of all packets. The orders got through after 11 and 26
repeats. Then both paths died: the robot arrived, waited 8 s and came back alone. The serial path has only a unit
test with noise, no real radio yet. A radio transmitter can be located: with a silence time the robot can go with
the operator's side quiet, but the robot itself still sends one short report per second.
