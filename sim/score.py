"""Scoreboard of a trained policy in the fast simulator.

  python sim/score.py ~/go1/runs/walk/last.pt

Per command: measured speed, tracking error, cost of transport, falls per robot-minute. `full` adds the
training disturbances (friction, mass, delay, noise, pushes); `clean` has none.
"""
import os
import sys

import numpy as np
import torch

from export_walk import layers
from fast_env import Go1

COMMANDS = {
    "stand": (0, 0, 0, 0, 0, 0), "0.3 m/s": (.3, 0, 0, 0, 0, 0), "0.5 m/s": (.5, 0, 0, 0, 0, 0), "1.0 m/s": (1, 0, 0, 0, 0, 0),
    "1.5 m/s": (1.5, 0, 0, 0, 0, 0), "back 0.5": (-.5, 0, 0, 0, 0, 0), "side 0.4": (0, .4, 0, 0, 0, 0), "turn 1.0": (0, 0, 1, 0, 0, 0),
    "low": (.5, 0, 0, -.08, 0, 0), "pitch": (.3, 0, 0, 0, .2, 0),
}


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
    n, secs = 64, 8
    print(f"{'command':10s} {'mode':6s} {'vx':>6s} {'vy':>6s} {'yaw':>6s} {'height':>7s} {'error':>6s} {'CoT':>5s} {'falls/min':>9s}")
    for mode, random in (("clean", 0.), ("full", 1.)):
        env = Go1(n, 4, 99, random, 1., (0,) * 6)
        for name, cmd in COMMANDS.items():
            env.set(random, 1., cmd)
            obs, _ = env.reset()
            v, power, falls, k, z = np.zeros((n, 3)), 0., 0, 0, 0.
            for t in range(secs * 50):
                obs, priv, _, done = env.step(act(obs))
                falls += int((done == 1).sum())
                if t >= 100:
                    v[:, :2] += priv[:, :2]
                    v[:, 2] += obs[:, 2] * 4  # body yaw rate
                    z += priv[:, 3].mean() / 5 + .28; power += env.terms[:, 4].mean(); k += 1
            m = v / k
            speed = np.hypot(m[:, 0], m[:, 1]).mean()
            err = np.abs(m - np.array(cmd[:3])).max(1).mean()
            cot = power / k / (12.7 * 9.81 * speed) if speed > .1 else float("nan")
            print(f"{name:10s} {mode:6s} {m[:,0].mean():6.2f} {m[:,1].mean():6.2f} {m[:,2].mean():6.2f} {z/k:7.3f} {err:6.3f} {cot:5.2f} {falls/(n*secs/60):9.2f}")
        env.close()


if __name__ == "__main__":
    main()
