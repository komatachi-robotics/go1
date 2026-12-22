"""Scoreboard of a trained get-up policy in the fast simulator.

  python sim/score_rise.py ~/go1/runs/rise/last.pt

Robots fall from random attitudes with the joints braked, then have 6 s. A robot has stood up when it is
upright, at least 24 cm high, near the standing pose and quiet at the end. By attitude at the start.
"""
import os
import sys

import numpy as np
import torch

from export_walk import layers
from fast_env import Go1

DEFAULT_Q = np.array([-.1, .8, -1.5, .1, .8, -1.5, -.1, 1., -1.5, .1, 1., -1.5])


def main():
    os.nice(5)
    torch.set_num_threads(1)
    ls = [(w.astype(np.float32), b.astype(np.float32)) for w, b in layers(torch.load(sys.argv[1], weights_only=True)["net"])]

    def act(x):
        for k, (w, b) in enumerate(ls):
            x = x @ w.T + b
            if k + 1 < len(ls):
                x = np.where(x > 0, x, np.expm1(np.minimum(x, 0)))
        return x
    n, ticks = 512, 298
    print(f"{'mode':6s} {'start':8s} {'robots':>6s} {'stood up':>9s} {'median s':>9s} {'slowest s':>10s} {'peak rad/s':>11s}")
    for mode, random in (("clean", 0.), ("full", 1.)):
        env = Go1(n, 4, 99, random, 1., (0,) * 6, task="rise")
        obs, priv = env.reset()
        g = obs[:, 5].copy()
        good, peak = np.zeros((ticks, n), bool), np.zeros(n)
        for t in range(ticks):
            obs, priv, _, done = env.step(act(obs))
            assert not (done == 2).any(), "episode ended early"
            speed = np.abs(obs[:, 24:36] * 20)
            peak = np.maximum(peak, speed.max(1))
            good[t] = ((obs[:, 5] < -.95) & (priv[:, 3] / 5 + .28 > .24)
                       & (np.abs(obs[:, 12:24]).max(1) < .35) & (speed.mean(1) < 1.5) & (done == 0))
        # Time of the last tick that was not good yet.
        since = ticks - np.argmin(good[::-1], 0)
        since[good.all(0)] = 0
        ok = good[-25:].all(0)
        for name, who in (("feet", g < -.7), ("side", np.abs(g) <= .7), ("back", g > .7), ("all", g < 9)):
            s = since[who & ok] * .02
            if who.any():
                print(f"{mode:6s} {name:8s} {who.sum():6d} {100 * ok[who].mean():7.1f} % {np.median(s) if len(s) else float('nan'):9.2f} "
                      f"{s.max() if len(s) else float('nan'):10.2f} {np.percentile(peak[who], 95):11.1f}")
        env.close()


if __name__ == "__main__":
    main()
