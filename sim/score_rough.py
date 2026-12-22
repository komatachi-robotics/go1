"""Scoreboard of a walking policy on broken ground with a load, in the fast simulator.

  python sim/score_rough.py ~/go1/runs/rough/last.pt [another.pt ...]

Ground: hills to 15 degrees, blocks to 12 cm, stairs of 11.5 cm, trenches a foot can fall into, stones; a quarter
flat. Load up to 4.5 kg on the back, random friction, motor strength, delay, noise, and pushes to 1 m/s.
"""
import os
import sys

import numpy as np
import torch

from export_walk import layers
from fast_env import Go1


def main():
    os.nice(5)
    torch.set_num_threads(1)
    n, ticks = 384, 500
    print(f"{'policy':24s} {'ground':6s} {'command':>12s} {'speed':>6s} {'under half speed':>17s} {'falls/robot-min':>16s}")
    for path in sys.argv[1:]:
        ls = [(w.astype(np.float32), b.astype(np.float32)) for w, b in layers(torch.load(path, weights_only=True)["net"])]

        def act(x):
            for k, (w, b) in enumerate(ls):
                x = x @ w.T + b
                if k + 1 < len(ls):
                    x = np.where(x > 0, x, np.expm1(np.minimum(x, 0)))
            return x
        for task, cmd in (("walk", (.5, 0, 0)), ("walk", (1., 0, 0)), ("rough", (.3, 0, 0)), ("rough", (.5, 0, 0)), ("rough", (.8, 0, 0)), ("rough", (0, 0, .8))):
            env = Go1(n, 4, 7, 1., 1., (*cmd, 0, 0, 0), task=task)
            obs, _ = env.reset()
            falls, v = 0, []
            for _ in range(ticks):
                obs, priv, _, done = env.step(act(obs))
                falls += int((done == 1).sum())
                v.append(priv[:, 0].copy() if cmd[0] else obs[:, 2] * 4)
            v, want = np.array(v)[100:].mean(0), cmd[0] or cmd[2]
            print(f"{'/'.join(path.split('/')[-2:]):24s} {task:6s} {('x %.1f m/s' % cmd[0]) if cmd[0] else 'turn %.1f' % cmd[2]:>12s} {v.mean():6.2f} {100 * (v < want / 2).mean():15.0f} % {falls / (n * ticks * .02 / 60):16.2f}", flush=True)
            env.close()


if __name__ == "__main__":
    main()
