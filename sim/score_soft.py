"""How softly does a walking policy step? Clean simulator, flat ground.

  python sim/score_soft.py ~/go1/runs/walk/last.pt [another.pt ...]

Lift of the feet, how fast they come down at the ground, shaking of the body, and change of the motor orders.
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
    n = 32
    print(f"{'policy':24s} {'command':>9s} {'speed':>6s} {'lift mm':>8s} {'landing m/s':>12s} {'shaking rad/s':>14s} {'order change':>13s}")
    for path in sys.argv[1:]:
        ls = [(w.astype(np.float32), b.astype(np.float32)) for w, b in layers(torch.load(path, weights_only=True)["net"])]

        def act(x):
            for k, (w, b) in enumerate(ls):
                x = x @ w.T + b
                if k + 1 < len(ls):
                    x = np.where(x > 0, x, np.expm1(np.minimum(x, 0)))
            return x
        for v, turn in ((.25, 0), (.5, 0), (1., 0), (0, .8)):
            env = Go1(n, 4, 5, 0., 1., (v, 0, turn, 0, 0, 0))
            obs, _ = env.reset()
            speed, high, gyro, change, last = [], [], [], [], None
            for t in range(300):
                a = act(obs)
                obs, priv, _, _ = env.step(a)
                if t >= 100:
                    speed.append(priv[:, 0].mean() if v else obs[:, 2].mean() * 4); high.append(priv[:, 13:17] / 10); gyro.append(obs[:, :2] * 4)
                    change.append(np.abs(a - last).mean())
                last = a
            z = np.array(high)
            down = np.diff(z, axis=0) / .02
            hits = [-down[max(t - 1, 0):t + 1, i, k].min() for t in range(1, len(down)) for i in range(n) for k in range(4) if z[t, i, k] > .005 >= z[t + 1, i, k]]
            tops = [z[t, i, k] for t in range(2, len(z) - 2) for i in range(n) for k in range(4) if z[t, i, k] > .015 and z[t, i, k] == z[t - 2:t + 3, i, k].max()]
            print(f"{'/'.join(path.split('/')[-2:]):24s} {f'{v} m/s' if v else f'turn {turn}':>9s} {np.mean(speed):6.2f} {1000 * np.median(tops or [0]):8.0f} {np.median(hits or [0]):12.2f} {np.std(gyro):14.2f} {np.mean(change):13.2f}")
            env.close()


if __name__ == "__main__":
    main()
