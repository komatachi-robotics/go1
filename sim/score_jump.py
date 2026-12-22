"""Scoreboard of a trained jump policy in the fast simulator.

  python sim/score_jump.py ~/go1/runs/jump/last.pt

Per command: rise of the body above its take-off height, length, time with all feet in the air, lowest foot
at the top of the jump, and the share that lands and stands. A robot that never leaves the ground fails.
"""
import os
import sys

import numpy as np
import torch

from export_walk import layers
from fast_env import Go1

TAKEOFF_Z, STAND_Z = .30, .28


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
    n = 64
    print(f"{'command':14s} {'mode':6s} {'rise cm':>8s} {'length':>7s} {'side':>6s} {'air ms':>7s} {'feet cm':>8s} {'landed':>7s}")
    for mode, random in (("clean", 0.), ("full", 1.)):
        env = Go1(n, 4, 99, random, 1., (0,) * 6, task="jump")
        for height, length in ((.08, 0), (.15, 0), (.10, .3), (.15, .6), (.20, .6)):
            env.set(random, 1., (length, 0, 0, height, 0, 0))
            obs, _ = env.reset()
            start = np.array([env.pose(i)[:7] for i in range(n)])
            top, air, feet, fell = np.zeros(n), np.zeros(n), np.zeros(n), np.zeros(n, bool)
            # The first jump starts within .8 s and is over 1.2 s later; the next one is at least 2.2 s away.
            for t in range(100):
                obs, priv, _, done = env.step(act(obs))
                fell |= done == 1
                up = (priv[:, 4:8] == 0).all(1) & ~fell
                air += up
                z = priv[:, 3] / 5 + STAND_Z
                top = np.maximum(top, np.where(up, z, 0))
                feet = np.maximum(feet, np.where(up, priv[:, 13:17].min(1) / 10, 0))
            end = np.array([env.pose(i) for i in range(n)])
            d = end[:, :2] - start[:, :2]
            yaw = 2 * np.arctan2(start[:, 6], start[:, 3])
            forward, side = np.cos(yaw) * d[:, 0] + np.sin(yaw) * d[:, 1], np.cos(yaw) * d[:, 1] - np.sin(yaw) * d[:, 0]
            good = ~fell & (air >= 3) & (np.abs(end[:, 2] - STAND_Z) < .06) & (np.linalg.norm(end[:, 7:10], axis=1) < .3)
            ok = ~fell if (~fell).any() else np.ones(n, bool)
            print(f"{height*100:3.0f} cm, {length:.1f} m  {mode:6s} {100*(np.maximum(top[ok], TAKEOFF_Z)-TAKEOFF_Z).mean():8.1f} {forward[ok].mean():7.2f} "
                  f"{np.abs(side[ok]).mean():6.2f} {20*air[ok].mean():7.0f} {100*feet[ok].mean():8.1f} {good.mean():7.0%}")
        env.close()


if __name__ == "__main__":
    main()
