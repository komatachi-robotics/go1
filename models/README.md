# models

`walk.bin` is the default policy: our own, trained on a Mac mini with `sim/train_walk.py`, first on flat ground, then
with `--task rough`: broken ground, and up to 4.5 kg on the back. Trot with speed, turn and body height. One step takes
0.12 ms on the robot's Raspberry Pi.

Then it learned to step softly: the lift of the feet is an order (`GO1_LIFT`), and a hard landing costs. Same tests for both, in the
fast simulator (`sim/score_soft.py` without disturbance; `sim/score_rough.py` with random friction, mass, delay, noise and pushes):

| Test | Before | Soft steps |
|---|---:|---:|
| 0.25 m/s, flat: lift of the feet, ordered 40 mm | 73 mm | 21 mm |
| 0.25 m/s, flat: speed of the foot at the ground | 1.34 m/s | 0.63 m/s |
| 0.5 and 1.0 m/s, flat: falls | 0 | 0 |
| 0.3 / 0.5 / 0.8 m/s, rough: falls per robot-minute | 0.22 / 0.30 / 0.33 | 0.12 / 0.28 / 0.34 |
| 0.3 / 0.5 / 0.8 m/s, rough: robots under half speed | 3 / 2 / 3 % | 7 / 5 / 5 % |

On rough ground use a lift of 0.08 m. With 0.04 m, 12 to 13 % of the robots are under half speed there.

**On the robot, the policy before:** walks on a flat floor at 0.25 m/s, among them 1 m to a point and back, no fall, at most 5 degrees
of tilt. It lifted the feet 75 to 112 mm and put them down at 1.4 to 1.5 m/s: rough to look at. The soft steps are not yet on the robot.

`sim/check_real.py` runs the real `go1d`, `go1-policy` and `go1-core` against a simulated robot with faults: late measurements
(16 ms), weak motors (80 %), stiff joints, smooth or rough floor, wrong sensors (2 degrees, 0.04 rad), noise, a shifted centre of
mass, and several of them at once. Each run stands up, walks forward, back and left, turns and lies down. One run per case:

| Policy | Cases without a fall | Largest tilt, perfect robot | Largest tilt, all cases |
|---|---:|---:|---:|
| `walk.bin` | 12 of 12, three of them 3 kg heavier | 7 degrees | 13 degrees |
| `wtw.bin` | 7 of 7 tried | 12 degrees | 16 degrees |

At 0.2 m/s the way walked is wrong by up to 47 % with several faults at once: a slow robot needs its odometry, not the clock.


`jump.bin`: our own jumping policy, trained with `sim/train_walk.py --task jump --top 4`. It crouches, pushes, pulls the feet
up, lands and stands. The robot jumped lower than the policy before promised: it is about 3 kg heavier than its model and
pushes weaker. This one was trained with that. Rise is the body height above take-off (0.30 m). `sim/score_jump.py`, 64 robots with
random mass, strength, friction, delay, noise and pushes:

| Command | Rise | Length | Landed |
|---|---:|---:|---:|
| 12 cm, in place | 11 cm | 0.04 m | 100 % |
| 20 cm, in place | 19 cm | 0.00 m | 100 % |
| 30 cm, in place | 27 cm | 0.03 m | 100 % |
| 20 cm, 0.6 m | 19 cm | 0.55 m | 100 % |
| 25 cm, 0.9 m | 20 cm | 0.73 m | 100 % |

Through the real `go1-core` with a robot that is 3 kg heavier and 15 ms late: 6 jumps, all landed, up to 0.75 m long.
Flat ground only. **On the robot, the policy before:** 5 jumps, all landed, at most 7 degrees of tilt; the largest about
9 cm high (from the time in free fall) and 0.33 m long. This one is not yet on the robot.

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

`balance.bin`: our own balance policy, trained with `sim/train_walk.py --task diag`. It holds one front leg and the opposite
hind leg up and stands on the other two. In the training simulator with all disturbances, 94 to 100 % stay up for 12 s.
Simulation only so far. `--task two` trains standing and walking on the two hind legs; there is no released policy for it yet.
