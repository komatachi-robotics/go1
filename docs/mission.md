# Missions

Go to a point, deliver, come back. Everything below runs in simulation on flat ground. **Not yet on the robot.**

## Position without GPS

`go1-nav` computes speed and position 500 times per second from the joint angles, joint torques and the IMU. A
foot that carries weight does not move, so the body moves against it. No GPS and no camera is needed. In
`sim/check_mission.py` the position was 15 cm wrong after 3 m, and grows with distance. On the robot the
heading of the IMU also drifts. Cameras must correct both on long ways: open work.

## Go and return

```sh
go1ctl stand
go1ctl goto 3 1            # metres from the start pose: x forward, y left
go1ctl return              # back along the way it came, without loops
go1ctl stop
```

`POST /goto` also takes `{"points": [[x, y], ...], "speed": 0.5}`. The mission runs in `go1d` on the robot. When
the robot does not get closer for 6 s it stops and reports `stuck`. It does not yet see obstacles or trenches.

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
