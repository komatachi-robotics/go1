# Perception

## What runs now

`cameras/` replaces Unitree's camera programs. One program per camera, `eye`, takes the USB pictures, computes
distance, and sends ground points to `go1d` on the Pi. No ROS and no camera SDK.

Measured on the robot, 2026-12-24, all five cameras at the same time:

| | Unitree | `eye` |
|---|---:|---:|
| Pictures per second | 10 | 19 to 25 |
| Points per picture, front | about 660 | about 2800 |
| Picture to points on the network | | 73 to 107 ms, of that 44 to 67 ms in the camera |
| Chin camera | no points | 20 per second |

- Range 0.2 to 2.5 m. The full 1856 x 800 picture is used, 32 disparities, 9 x 9 blocks, on two cores.
- `make_maps.py` makes one calibration file per camera. It fits the small turn between the two lenses as a rotation.
  The older vertical-only fit left the distance wrong: the cameras disagreed about the height of the floor by up to
  14 cm. The side, chin and belly cameras now agree within 3.5 cm.
- The floor is then set level and to one height for all cameras, with the matcher of `eye` itself. The median height of
  the floor then differs by up to 5 cm between the cameras.
- Wrong matches make small patches. Patches below 200 pixels are dropped. Points on the floor within 0.8 m, before and
  after: chin 92 to 100 %, belly 93 to 100 %, right 81 to 98 %, left 55 to 81 % (real objects stand on the left).
- The map (`go1-terrain`, `ground.rs`) keeps a height and an error for each cell. The error of one look is
  12 mm + 30 mm per m². A height difference is an obstacle only if it is larger than the step limit plus twice its error.
  On a recording in a room with a free floor ahead, false obstacles in the way fell from 263 cells to 19 (0.7 s of pictures) or 36 (8 s).
- Not solved: a few false obstacles still appear on the shiny parquet, one about 0.75 m ahead.

```sh
python cameras/make_maps.py cameras.json pairs/ maps/ --roll R --pitch P    # values of go1-watch
cameras/install.sh on maps/     # now and after each power-on; `state` and `off` also exist
```

**Then level the cameras with the robot itself.** `make_maps.py` knows only that a floor is flat. When the robot stands, its joint
angles say where the floor is. On our robot all five cameras saw the floor 2 to 8 cm too high; after `cameras/level.py` about 1 cm.
Record a short walk on a free flat floor, standing still for 3 s before and 2 s after it:

```bash
sudo python3 points.py 26 points.bin                              # on the Pi: tools/points.py, during the walk
python cameras/level.py points.bin robot.rec SHIFT maps/ level/ corrected.bin
cargo run --release -p go1-nav --example sight -- corrected.bin robot.rec SHIFT   # what the obstacle stop makes of it
```

`robot.rec` is the `GO1_RECORD` of `go1-policy`; SHIFT is when it started on the clock of `points.bin`, in seconds. `sight` replays a
run through the map and the obstacle stop, and prints what was in the way: `GRID=9.1` also prints the map at 9.1 s.

`install.sh on` also stops these Unitree programs after each power-on: `point_cloud_node`, `example_point`,
`mqttControlNode`, `wsaudio`, and on the Pi `node_lcm`, `node_obstacle_*`. **Unitree's obstacle avoidance and app video do not
work then.** Nothing is deleted. `off` and a restart bring everything back.

`go1d` shows the map on its page and at `GET /map`. A click on the map sends the robot there.

## Obstacle stop

Driving by hand (page, `go1ctl move`, API) slows down and stops before steps over 8 cm, walls and edges, also when the
driver still pushes. The speed is always one from which the robot can stop

- before the next obstacle in the direction of travel, and
- going forward, on ground it has seen. The bottom of a trench is never seen, so this also stops before a trench.

Turning is always free. Without pictures the limit is 0.2 m/s. In the dark the pictures
come but show no ground: it does not walk forward. Backward and sideways only obstacles in the map count: what
no camera has seen is not known. Switch it off with the box on the page, `stop=off` or `"obstacle_stop": false`.

`sim/check_stop.py`, driver pushing on: trench and wall, at 0.5 and 1.0 m/s, the body centre stops 0.43 to 0.56 m before
the edge (the nose is 0.34 m ahead of the centre). On the robot it stopped
each of four slow walks, three times for a strip that no camera sees (corrected) and once for a real object at the side.
