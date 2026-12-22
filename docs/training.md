# Training

All training runs on a normal computer. The numbers here are from a Mac mini M4 with 16 GB.

## Walking policy

```sh
make setup
make train MINUTES=25 RUN=~/go1/runs/walk        # about 0.8 GB of memory, low priority
python sim/score.py ~/go1/runs/walk/last.pt      # scoreboard, set MENAGERIE first
python sim/export_walk.py ~/go1/runs/walk/last.pt models/walk.bin
bash sim/sim_test.sh "vx=0.5 secs=4"
```

- `sim/fast` steps many robots in MuJoCo from Rust. With 6 threads it does about 66,000 policy
  ticks per second, and about 40,000 with learning. The first trainer did 2,200.
- Each robot has its own friction, mass, motor strength, damping, delay and sensor noise, and gets pushes.
  The joint target speed limit of `go1-core` is part of the model.
- The commands are speed (forward, side, turn), body height, pitch and roll.
- The level in `log.csv` goes from 0 to 1. It raises speed and disturbances while the robots follow the command.
- `sim/sim_test.sh` is the final check. It runs the real `go1-core` and `go1-policy` against a second,
  independent simulator with self-contact.
- The trainer stops itself above 3 GB of memory.

## Jumping policy

```sh
python sim/train_walk.py --task jump --out ~/go1/runs/jump --minutes 20
python sim/score_jump.py ~/go1/runs/jump/last.pt
python sim/export_walk.py ~/go1/runs/jump/last.pt models/jump.bin
bash sim/sim_test.sh "jump=0.15 dist=0.3 secs=3"
python sim/check_api.py      # go1ctl -> go1d -> go1-policy -> go1-core -> simulated robot
```

The simulator gives the policy a clock and a planned body path: crouch 0.3 s, push, flight, landing.
Height is 0.06 to 0.20 m and length 0 to 0.6 m.

## Terrain experiment

Run from the repository root with MENAGERIE set to the unitree_go1 directory
in MuJoCo Menagerie. Tested with MuJoCo 4.1.0, Gymnasium 1.4.0, Stable
Baselines3 2.9.2, PyTorch 2.15.0 and NumPy. Cargo and Python must share
CARGO_TARGET_DIR if set.

```sh
cargo build --release -p go1-terrain --example depth_pipe
python sim/train_terrain.py
python sim/train_terrain.py --steps 65536 --save /tmp/go1-terrain.zip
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

### Curriculum and inertial estimate

The obstacle height or gap width increases from 25% to 50%, 75% and 100%
of the test geometry at episode boundaries after each quarter of the budget.
Evaluation always uses full size. The map uses an accelerometer integrated
at 500 Hz from rest, with independent Gaussian noise (0.03 m/s² standard
deviation per axis). The simulator supplies perfect orientation, zero bias
and known starting height. Explicit Euler damping keeps accelerometer readings
consistent with the velocity update. This changes dynamics from the original
baseline. Foot odometry is recorded alongside the IMU for comparison.

In a seed 7 run of 65,536 transitions, PPO walked 5.17 m forward on the flat
and 3.85 m on the step course in eight seconds. It fell on the gap and hurdle.
With terrain masked it fell on all four courses. Flat-ground final position
error was 3.4 cm from the simulated IMU and 62.6 cm from foot odometry.
A single rollout with ideal attitude cannot establish real IMU accuracy.

### Standing jump

Run `python sim/train_jump.py` to test the saved trajectories. Add
`--generations 8 --seed 42` to rerun the cross-entropy search. The search
optimizes crouch, push-off and tuck targets on flat ground, the step and
the gap. A second search rewards foot clearance over the hurdle span.

From a fixed home pose the simulated camera looks at a feature 36–40 cm
ahead. A rule chooses one of two open-loop trajectories using observed
relief and landing heights. The gap floor becomes visible at this distance.
No action is selected for flat ground or all-unknown input. This test
does not include walking up to the takeoff point.

At five starts spaced 1 cm apart per feature, all 15 trials ended upright
after three seconds with all feet grounded beyond the obstacle. Physics
ticks were checked for contact with the gap floor and hurdle. These are
development cases, including distances used during search. They do not
establish performance on unseen terrain.

Both experiments use Menagerie position actuators. There is no hardware
output, live stereo rectification or lidar driver. The policies are
incompatible with go1-policy and have no hardware safety validation.

### Original CPU baseline (commit 2ffff6f)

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
