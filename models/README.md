# models

`walk.bin` is the default policy: our own, trained on a Mac mini with `sim/train_walk.py`, first on flat ground, then
with `--task rough`: broken ground, and up to 4.5 kg on the back. Trot with speed, turn and body height. One step takes
0.12 ms on the robot's Raspberry Pi.

Measured with `sim/score.py` and `sim/score_rough.py` in the fast simulator, with random friction, mass, delay, noise and
pushes. "Before" is the policy without rough training:

| Command | Ground | Speed before | Speed | Falls per robot-minute before | Falls per robot-minute |
|---|---|---:|---:|---:|---:|
| 0.5 m/s | rough | 0.37 | 0.47 | 1.53 | 0.25 |
| 0.8 m/s | rough | | 0.74 | 2.06 | 0.31 |
| turn 0.8 rad/s | rough | | 0.76 | 1.36 | 0.28 |
| 0.5 m/s | flat | 0.48 | 0.51 | 0 | 0 |
| 1.0 m/s | flat | 0.99 | 1.02 | 0 | 0 |
| 1.5 m/s | flat | 1.50 | 1.53 | 0 | 0 |

Weak points: without disturbance 1.5 m/s gives 1.59, and "8 cm lower" gives 4 to 5 cm. It has run on the
robot only in the air, on a stand, with `tools/robot.py gentle` (0.5 rad/s, 5 N·m): 8 s of slow steps, no fault, joints within 0.07 rad
in the standing pose, at most 1.2 N·m at a joint. On the floor it stood up and stood for 5 s: 4.4 degrees nose up, 5 and 9 N·m in the front and rear knees.
The simulated robot does the same when it is 3 kg heavier than the model (12.7 kg). On the floor it took slow steps
four times, 0.2 to 0.25 m/s ordered for 2.5 to 4 s: no fall, no fault, at most 5 degrees of tilt, and 10 to 25 cm of way. Three times
the obstacle stop took a strip that no camera sees for a trench. The fourth time the robot slid to the right, 1.5 to 2 cm/s, towards
a real object. `LineHold` in `go1-policy` now takes such a slide back: 20 cm became 4 cm in simulation with a heavy robot, late
measurements and a wrong attitude sensor. Not yet on the robot. **Its walk at full speed on the floor is not yet tested.** `wtw.bin` has walked there.

`sim/check_real.py` runs the real `go1d`, `go1-policy` and `go1-core` against a simulated robot with faults: late measurements
(16 ms), weak motors (80 %), stiff joints, smooth or rough floor, wrong sensors (2 degrees, 0.04 rad), noise, a shifted centre of
mass, and several of them at once. Each run stands up, walks forward, back and left, turns and lies down. One run per case:

| Policy | Cases without a fall | Largest tilt, perfect robot | Largest tilt, all cases |
|---|---:|---:|---:|
| `walk.bin` | 12 of 12, three of them 3 kg heavier | 7 degrees | 13 degrees |
| `wtw.bin` | 7 of 7 tried | 12 degrees | 16 degrees |

At 0.2 m/s the way walked is wrong by up to 47 % with several faults at once: a slow robot needs its odometry, not the clock.


`jump.bin`: our own jumping policy, trained in 20 minutes with `sim/train_walk.py --task jump`. It crouches,
pushes, pulls the feet up, lands and stands. Rise is the body height above take-off (0.30 m). Measured in
simulation through the real `go1-core`, one run each, all landed:

| Command | Rise | Length |
|---|---:|---:|
| 8 cm, in place | 8.3 cm | 0.03 m |
| 15 cm, in place | 16.0 cm | 0.00 m |
| 20 cm, in place | 21.1 cm | 0.02 m |
| 10 cm, 0.3 m | 10.0 cm | 0.31 m |
| 15 cm, 0.6 m | 13.5 cm | 0.51 m |
| 20 cm, 0.6 m | 18.1 cm | 0.53 m |

With random mass, friction, delay, noise and pushes in the fast simulator, 98 to 100 % of 64 robots land and
stand for each command in its scoreboard. Flat ground only. **It has not run on the robot.**

`rise.bin`: our own get-up policy, trained in 25 minutes with `sim/train_walk.py --task rise`. Scoreboard
(`sim/score_rise.py`, 512 robots dropped at random attitudes, up to 6 s to stand):

| Conditions | Stood up | Median time |
|---|---:|---:|
| Calm | 99.6 % | 1.4 s |
| Random mass, friction, delay, noise and pushes | 94.9 % | 1.7 s |

Flat ground only. **It has not run on the robot.**

`wtw.bin`: the pretrained gait-conditioned policy from walk-these-ways
(Margolis and Agrawal, "Walk These Ways", CoRL 2022, MIT license, see `WTW-LICENSE`),
checkpoint `gait-conditioned-agility/pretrain-v0`, exported with `sim/export_wtw.py`.
The export equals PyTorch on the original TorchScript files (difference 0.0).
`go1-policy` loads it and runs it with half-float weights (median error 0.04 %).
