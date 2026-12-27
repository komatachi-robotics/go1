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
go1ctl return              # back along the way it came, without loops, and turned as at the start
go1ctl stop
```

`POST /goto` also takes `{"points": [[x, y], ...], "speed": 0.5}`. The mission runs in `go1d` on the robot. When
the robot does not move for 6 s it stops and reports `stuck`.

## Around obstacles and trenches

With `GO1_POINTS_LISTEN` set, `go1d` takes ground points from a camera (`crates/go1-proto/src/points.rs`), builds a
12 m height map around the robot, and plans a way 5 times per second.

- A step higher or deeper than `GO1_MAX_STEP` (0.08 m) is blocked, with room for the body.
- `GO1_LIFT` is the lift of the feet: 0.04 m on a floor, 0.08 m (default) on broken ground. `deploy/pi/go1.env` has 0.04.
- Ground steeper than 24 degrees is blocked too. The walking policy was trained to 15 degrees.
- The robot keeps its chosen way unless another one is clearly shorter. Unseen ground right beside it is expensive: it turns and looks first.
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

## Delivery over broken ground

```sh
python sim/delivery.py 1 2 3                                          # layouts; writes ~/go1/runs/delivery
python sim/delivery_film.py ~/go1/runs/delivery/layout1.npz film.mp4  # film of a recording
python sim/world.py 200 | cargo run --release -p go1-nav --example explore
```

The station is 12 m away. Between: uneven ground, craters to 35 cm deep, blocks, and an open trench 0.6 m wide and deep
that can only be crossed where rubble fills it. The robot carries 2 kg, stands 5 s at the station, hands the load over and
comes back. It knows only where the station is, uses its simulated front camera and its own position estimate, and nobody
drives.

With full physics and the real programs, 8 of 8 layouts in the last round (5, 12 to 16, 143, 249): out in 28 to 106 s, back in
30 to 48 s, 13 to 19 cm from the start at the end, tilt at most 11 degrees, no contact of the body or the shins with ground
or blocks. A shin touching within 6 cm of its foot counts as the foot.

`explore` tests only the way finding, without legs and physics: the real map, planner and route code on 200 random layouts in
two minutes. On 300 layouts, 290 of the 294 possible ones were delivered. 2 ended in a safe stop, 1 in the trench and 1 in a pit.

The legs measure 3 to 4 % too long. Without a marker the robot therefore stops about 0.5 m before the station. The way back
has no such error, since it follows its own way.

## Station with a marker

```sh
go1ctl goto 12 0 marker=7 search=on   # to about x = 12 m, then to the place 1 m before marker 7, with the nose to it
python -c "import cv2; cv2.imwrite('7.png', cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 7, 1800))"
```

- Print the marker with a black square of 0.36 m on white, with at least 6 cm of white around it (0.5 x 0.5 m). It hangs
  upright, with its middle about 0.35 m above the ground.
- While such a mission runs, `go1d` takes the front picture from `go1-cam` (`face` in `GO1_CAMERAS`), the same way as its
  page does. `go1-marker` finds the corners and the number. With the calibration file of `eye` and the roll and pitch of the
  IMU this gives the place and the heading of the marker.
- A sighting counts only with the right number, within 3 m, within 1.5 m of the ordered place, and not in a fast turn. At
  least 4 of the last 9 must agree within 0.3 m and 20 degrees. The middle one of them moves the end of the route.
- In the last 0.5 m the robot turns its nose to the marker and may walk sideways. Its obstacle stop stays on. Setting the
  feet moves it 3 to 5 cm and turns it up to 5 degrees, so it stands, measures again, and corrects up to two times. If it
  is not within 10 cm and 5 degrees then, the mission ends as `stuck`.
- The camera calibration covers 46 degrees to each side. A robot that comes from the side can miss the marker. With
  `search=on` it then turns once on the spot at the ordered place and looks for it.
- If the marker is not seen, the mission ends at the ordered place, as without a marker. `GET /state` shows
  `mission.marker.place`: null until the marker is sure.
- Settings of `go1d`: `GO1_MARKER_LENS`, the calibration file of the face camera, and `GO1_PICTURE_DELAY`, the age of a
  picture when `go1-cam` has answered, in ms.

With full physics, a made-up fisheye lens, noise, and pictures that arrive 0.2 s late (`sim/delivery.py`, 2 kg):

| Layout | Miss without marker | Miss with marker | Heading error |
|---|---:|---:|---:|
| 1 | 0.51 m | 0.06 m | 1.8 degrees |
| 2 | 0.45 m | 0.05 and 0.06 m | 3.6 and 2.4 degrees |
| 5 | 0.48 m | 0.07 m, twice | 0.6 and 0.4 degrees |
| 12 | 0.44 m | 0.07 m | 0.8 degrees |
| 1, station 0.42 m and 15 degrees off | | 0.08 m | 1.9 degrees |
| 1, marker seen only by the search | | 0.06 m | 1.2 degrees |
| 1, no marker, or a wrong number | | 0.52 m | |

The robot always stops 5 to 8 cm short, most of it when it sets its feet. One look at 1.8 m gives the heading within about
5 degrees, so the last metre decides.

To test a picture of the real camera: `cargo run --release -p go1-marker --example find -- camera1.map face.jpg`.

**Not yet on the robot.** It needs there: the printed board, `camera1.map` on the Pi, and the measured age of a picture.
The front camera is known to measure the distance of the floor wrong ([perception](perception.md)), so the place found must be
checked with a tape measure first.

## Orders over bad radio

No radio is immune to jamming. `go1-link` makes the robot need very little of it.

- One order is one packet of at most 64 bytes. A mission needs one order.
- Each packet goes out on every path at once: Wi-Fi or cable (`udp:`) and serial radios (`serial:`). It is
  repeated until the robot confirms it.
- Packets are encrypted and signed (ChaCha20-Poly1305, shared key). Changed, foreign and repeated packets are refused.
- Driving over the internet from another computer: `GO1_LEASH=1.5` (s). When the driver is silent for that long, the robot stops
  and lies down softly (`sim/check_leash.py`). `tools/robot.py` sets it. Without it a mission goes on alone.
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
