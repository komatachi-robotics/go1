# Go1 terrain experiment

Run from the repository root with MENAGERIE set to the unitree_go1 directory
in MuJoCo Menagerie. Tested with MuJoCo 4.1.0, Gymnasium 1.4.0, Stable
Baselines3 2.9.2, PyTorch 2.15.0 and NumPy. Cargo and Python must share
CARGO_TARGET_DIR if set.

```sh
cargo build --release -p go1-terrain --example depth_pipe
python tools/train_terrain.py
python tools/train_terrain.py --steps 65536 --save /tmp/go1-terrain.zip
```

The first Python command checks geometry, contact displacement and two seconds
of trotting. The second runs the checks, trains CPU PPO in 512-step batches
and evaluates eight seconds per course or until a fall. The reference uses
zero residuals. The masked run hides heights and validity from the same
trained policy. Compare final forward and lateral displacement, falls and
position error. A single deterministic rollout on training geometry cannot
establish generalization or prove that a controller uses depth effectively.

A simulated camera casts 48 × 32 rays at 50 Hz against terrain only. The
Rust process projects axial depth and samples a rolling grid. Each observation
contains 32 motion and gait features, 84 body-relative heights and 84 known
flags. A missing return may indicate occlusion. Stored cells persist until
they scroll out or the episode resets. No moving objects are simulated.

The position estimate integrates changes in relative foot coordinates for
feet in contact across consecutive observations. It assumes no slip and
holds position in flight. Attitude and contact labels are ideal simulator
measurements. Ground truth drives rendering, rewards and evaluation.

This experiment uses Menagerie position actuators and a periodic trot with
learned residuals. Checkpoints are incompatible with go1-policy. There is
no hardware output, live stereo rectification, lidar driver or jump controller.

## Local CPU baseline

Seed 7, 65,536 transitions in 30.29 s (2,164 steps/s), including PPO
updates and terrain processing. The timer excludes setup and evaluation.
The table reports final flat-ground coordinates in metres and the number
of 50 Hz control steps before each fall. Blocked means the robot stayed
upright for 400 steps without crossing.

| Controller | Flat x, y | 10 cm step | 30 cm gap | 12 cm hurdle |
| --- | --- | --- | --- | --- |
| Reference | 2.35, -0.01 | blocked | 111 | blocked |
| PPO | 4.75, 0.64 | 94 | 67 | 94 |
| PPO with terrain hidden | 4.84, 1.34 | 330 | 94 | 174 |

No controller cleared an obstacle. The gap was unobserved, so its mask alone
cannot distinguish it from occluded floor. Position error reached 0.55 m
for PPO on flat ground and 1.10 m for the reference pushing against the step.
Do not use this estimate for navigation. The benchmark measures training
throughput. It does not predict the number of samples needed to learn a jump.
