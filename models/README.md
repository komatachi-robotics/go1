# models

`walk.bin` is the default policy: our own, trained on a Mac mini in 25 minutes (63 million steps) with
`sim/train_walk.py`. Trot with speed, turn and body height. 0.05 ms per step on an M4.

Measured in simulation through the real `go1-core` and `go1-policy`, 3 s per case, no falls:

| Command | `walk.bin` | `wtw.bin` |
|---|---:|---:|
| forward 0.5 m/s | 0.43 | 0.45 |
| forward 1.0 m/s | 0.93 | 0.87 |
| forward 1.5 m/s | 1.45 | 1.26 |
| forward 2.0 m/s | 1.97 | 1.36 |
| side 0.4 m/s | 0.35 | 0.42 |
| sideways drift at 1.5 m/s | 0.01 | 0.12 |

Also measured with `walk.bin`: back 0.5 gives 0.46 m/s, turn 0.8 gives 0.77 rad/s, body 8 cm lower at
0.5 m/s gives 0.44 m/s. **It has not run on the robot.** `wtw.bin` has.


`wtw.bin`: the pretrained gait-conditioned policy from walk-these-ways
(Margolis and Agrawal, "Walk These Ways", CoRL 2022, MIT license, see `WTW-LICENSE`),
checkpoint `gait-conditioned-agility/pretrain-v0`, exported with `sim/export_wtw.py`.
The export equals PyTorch on the original TorchScript files (difference 0.0).
`go1-policy` loads it and runs it with half-float weights (median error 0.04 %).
