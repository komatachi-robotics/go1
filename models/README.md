# models

`walk.bin` is the default policy: our own, trained on a Mac mini in about 55 minutes (102 million steps) with
`sim/train_walk.py`. Trot with speed, turn and body height. 0.05 ms per step on an M4.

Measured in simulation through the real `go1-core` and `go1-policy`, 3 s per case, no falls:

| Command | `walk.bin` | `wtw.bin` |
|---|---:|---:|
| forward 0.5 m/s | 0.47 | 0.45 |
| forward 1.0 m/s | 0.98 | 0.87 |
| forward 1.5 m/s | 1.44 | 1.26 |
| forward 2.0 m/s | 1.95 | 1.36 |
| side 0.4 m/s | 0.41 | 0.42 |
| sideways drift at 1.5 m/s | 0.03 | 0.12 |

Also measured with `walk.bin`: back 0.5 gives 0.49 m/s, turn 0.8 gives 0.76 to 0.80 rad/s, body 8 cm lower at
0.5 m/s gives 0.47 m/s. Falls in the fast simulator, with random commands, mass, friction, delay, noise and pushes up
to 1 m/s: 11 in 683 robot-minutes up to 1.5 m/s, 21 in 683 up to 2 m/s. Without disturbance: none in 683. **It has not run on the robot.** `wtw.bin` has.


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
