# Status

What has been tested, and where. "Robot" results are from one Go1 Pro.

On a Go1 Pro, firmware 0.1.9 / 0.1.39:

| Item | State |
|---|---|
| `walk.bin`, our own walking policy, also for rough ground with up to 4.5 kg | Tested in simulation, one fall per 3 to 4 minutes on rough ground with pushes ([numbers](../models/README.md)). **On the robot, before the soft steps:** 1 m trips at 0.25 m/s, and four short slow walks on a flat floor, 10 to 25 cm each, no fall and no fault, ended by the obstacle stop |
| `jump.bin`, our own jumping policy: up to 30 cm high and 0.9 m long | Tested in simulation with a robot that is 3 kg heavier and late: 6 jumps, all landed, 0.75 m far. **On the robot, the policy before:** 5 jumps, all landed; the largest about 9 cm high and 0.33 m far. **The new one (2026-12-27):** three shows with three jumps each on a loose cloth, all landed; 7 to 9 cm high in the show that was measured. Its long jumps are not yet tested there |
| Tricks from standing: bow, sit, wiggle, look_around, dance, pushups, twist, roll, party, wave ([control](control.md)) | Tested in simulation. **On the robot (2026-12-27):** all of them, no fault. `wave` stands on three legs, tilt up to 6 degrees |
| `balance.bin`, stand on two diagonal legs for 4 s: tricks `diagonal_right`, `diagonal_left` | Tested in simulation with a robot that is 3 kg heavier, weaker and late: both sides held, leaned 9° at most, moved 5 cm at most. Not yet on the robot. The language-model agent cannot order it |
| `go1-watch`: battery, remote, joints | Reads all of them on the robot (2026-12-22): 57 %, 21.86 V, 2.52 A, 123 Hz. The remote was off |
| Stop from the handheld remote (`L2 + B`) | Fault test in simulation. **Not yet on the robot** |
| Control page and `make drive` | Tested in a browser with the simulated robot |
| Delivery around a trench and a wall with 2 kg, seen by a simulated stereo camera ([missions](mission.md)) | 5 of 5 runs in simulation. The real cameras now send the same kind of points; not walked with them yet |
| Go to a point and return; orders under 90 % packet loss; return after radio silence ([missions](mission.md)) | Tested in simulation through the whole chain. **On the robot:** 1 m to a point and back three times, last end 9 cm and 4 degrees from the start by its own estimate. Packet loss and radio silence not yet there |
| Obstacle stop while driving by hand ([perception](perception.md)) | Simulation: stops before a trench and a wall at 0.5 and 1.0 m/s. **On the robot:** it stopped each slow walk, three times wrongly (a strip that no camera sees; corrected, not yet walked with it) and once for a real object at the side |
| Driving with the handheld remote ([control](control.md#handheld-remote)) | Simulation, whole chain. **Not yet on the robot** |
| Delivery of 2 kg over craters, blocks and a trench, 12 m and back ([mission](mission.md#delivery-over-broken-ground)) | Simulation, 8 of 8 layouts. **Not yet on the robot** |
| Stop at a station with a printed marker, front camera only ([mission](mission.md#station-with-a-marker)) | Simulation, 4 layouts: 5 to 7 cm and up to 4 degrees off, before 44 to 51 cm. **Not yet on the robot** |
| AI agent with voice and body tools: `go1-voice`, `go1-body` ([agent](agent.md)) | Walking in simulation. **On the robot:** talks, sees and feels, also with a person speaking; "Hermes, stop" is not reliable there. **No movement there yet** |
| `go1-start`: our controller at power-on ([control](control.md#start-at-power-on)) | **Runs on the robot** without motor permission. With permission: simulation only |
| Updates with a check and the way back ([updates](updates.md)) | Install and update **done on the robot**. The way back: simulation only |
| `go1-face`: lights and speaker ([hardware](hardware.md)) | Lights **run on the robot**, colours checked with its cameras |
| Own stereo on all five cameras, live height map in `go1d` ([perception](perception.md)) | **Runs on the robot**, 19 to 25 pictures per second per camera. Floor height within about 1 cm after `cameras/level.py` |
| Our controller on the real motors, `--gentle`, robot on a stand ([control](control.md)) | **Done on the robot**: standing pose in the air and back. No weight on the legs yet |
| Get up after a fall: `go1-core` allows one try after a tilt stop | Tested in simulation through the whole chain, falls to both sides, 2.3 to 2.5 s. **Not yet on the robot** |
| `go1-cam`: all five cameras, with Unitree's point cloud still at 10.6 Hz | Tested on the robot |
| `go1d` + `go1ctl`: state decode (including joints), token, limits, guards | Tested on the robot |
| `go1d`: stand, walk 0.2 m/s for 2 s (odometry 0.49 m), turn 0.4 rad/s for 2 s (odometry 30°, commanded 46°), lie down | Tested on the floor |
| `go1-policy`: learned walking policy (walk-these-ways) in pure Rust, no PyTorch; half-float NEON kernel; trot, pronk (hop), pace, bound | Equal to PyTorch (exporter: exact; runtime: within 1 %, median 0.04 %). Step time on the Pi's isolated core: 3.4 ms median, 4.9 ms worst (float32: 5.9 / 8.2 ms); budget 20 ms. MuJoCo, real go1-core + go1-policy against a simulated motor board (`sim/sim_test.sh`): stand-up from lying, trot 1.0 → 0.83 m/s, 2.0 → 1.58 m/s, turn 1.0 → 0.55 rad/s, pronk 0.3 → 0.23 m/s, bound 0.5 → 0.53 m/s, pace 0.3 → 0.36 m/s, no falls; 0.1-0.25 m/s drift to the left in every run. Robot, on the stand with legs hanging: stand pose, policy at zero speed 3 s, back; no fault; policy worst step 2.55 ms (FIFO 70, core 2), go1-core worst wake-up 51 µs. Floor: stand-up from lying, trot 0.3 m/s for 3 s, lie down; no fault, max tilt 0.26 rad, policy worst step 2.58 ms; drifted off the straight line. Then IMU heading hold (on by default), in simulation: side drift 0.07-0.25 → 0.01-0.04 m/s at all gaits; yaw capped at the trained ±1 rad/s (1.5 turned the wrong way) |
| `go1d` policy backend (`GO1_BACKEND=policy`) → `go1-policy serve` (state machine: passive, standing up, standing, walking, lying down, stopped; binary 50 Hz link `go1_proto::policy`) | Simulation end to end through HTTP: move refused while lying, stand, trot 0.5 m/s (0.9 m in 2 s), pronk, turn, bad gait and yaw 1.5 refused, lie down; **not yet on the robot** |
| `go1d` gaits on the floor: trot 0.3 m/s 1.5 s (0.51 m), stair gait with +4 cm foot lift 0.2 m/s 2 s (0.27 m), body -8 cm (measured -6.4 cm) and +3 cm (measured +1.3 cm), fast trot 0.6 m/s for 1 s (reached 0.31 m/s, 0.38 m) | Tested on the floor; foot lift height not measured; fast trot needs longer runs to reach speed |
| `go1d` simulation mode with `go1ctl`: stand, move, turn, camera, lie down, guards | Tested (no robot) |
| `LowCmd` encoder: equal to free-dog-sdk bytes, limits | Unit tests |
| Low-level link on a Go1 Pro: `LowState` decode (820-byte packet), one-joint position control of hip, thigh and calf with `go1-low` (robot on a stand, `Legged_sport` stopped) | Tested on the robot |
| `go1-core` on the Pi: real-time timing, one-joint swings from a 50 Hz client on the Mac, brake 100 ms after the last target | Tested on the robot (on a stand) |
| `go1-core` safety layer: limits, soft start, timeouts, latched faults | Unit tests |
| `go1-terrain` height map | Unit tests and simulated depth projection (see terrain experiment) |
| `go1-core`, all 12 joints on a stand: to a stand pose in 3 s, hold 3 s, back, brake. Pose within 0.22 rad (calves sag under their own weight at Kp 30), highest torque 7.8 N.m, no fault, worst wake-up 42 us | Tested on the robot |
| Locomotion | Walk-these-ways tested on the floor. Terrain PPO tested only in simulation. |
