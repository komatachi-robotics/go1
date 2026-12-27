"""Scoreboard of the policy that walks on two legs, in the fast simulator, without the noise of the training.

  python sim/score_two.py ~/go1/runs/two/last.pt [another.pt ...]

`up` is the part of the time with the body upright. `full` adds random friction, mass, delay, noise and pushes.
"""
import os
import sys

import numpy as np
import torch

from export_walk import forward, layers
from fast_env import Go1


def main():
    os.nice(5)
    torch.set_num_threads(1)
    n, ticks = 128, 500
    print(f"{'policy':18s} {'mode':6s} {'command':>12s} {'up':>5s} {'speed error':>12s} {'falls/robot-min':>16s} {'never fell':>11s}")
    for path in sys.argv[1:]:
        ls = [(w, b[:, None]) for w, b in layers(torch.load(path, weights_only=True)["net"])]
        for mode, random in (("clean", 0.), ("half", .5), ("full", 1.)):
            for name, cmd in (("stand", (0, 0, 0)), ("0.3 m/s", (.3, 0, 0)), ("turn 0.5", (0, 0, .5))):
                env = Go1(n, 4, 11, random, 1., (*cmd, .2, 0, 0), task="two")
                obs, _ = env.reset()
                falls, fell, up, err = 0, np.zeros(n, bool), [], []
                for t in range(ticks):
                    obs, _, _, done = env.step(forward(ls, obs.T).T.astype(np.float32))
                    falls += int((done == 1).sum()); fell |= done == 1
                    if t >= 100:
                        up.append(env.terms[:, 0].mean()); err.append(env.terms[:, 5].mean())
                print(f"{'/'.join(path.split('/')[-2:]):18s} {mode:6s} {name:>12s} {np.mean(up):5.2f} {np.mean(err):12.2f} {falls / (n * ticks * .02 / 60):16.2f} {100 * (1 - fell.mean()):9.0f} %")
                env.close()


if __name__ == "__main__":
    main()
