"""Write a trained walking policy for go1-policy, and check the Rust program against PyTorch.

  python sim/export_walk.py ~/go1/runs/walk/last.pt models/walk.bin
  python sim/export_walk.py ~/go1/runs/jump/last.pt models/jump.bin

The observation scaling is folded into the first layer, so the runtime needs no extra step.
"""
from pathlib import Path
import struct
import sys

import numpy as np
import torch


def layers(net):
    out = [(net[f"actor.{i}.weight"].double().numpy(), net[f"actor.{i}.bias"].double().numpy()) for i in (0, 2, 4, 6)]
    scale = 1 / (net["obs_norm.var"].double().sqrt().numpy() + 1e-2)
    w, b = out[0]
    out[0] = (w * scale, b - (w * scale) @ net["obs_norm.mean"].double().numpy())
    return out


def forward(ls, x):
    for k, (w, b) in enumerate(ls):
        x = w @ x + b
        if k + 1 < len(ls):
            x = np.where(x > 0, x, np.expm1(np.minimum(x, 0)))
    return x


def main():
    ls = layers(torch.load(sys.argv[1], weights_only=True)["net"])
    with open(sys.argv[2], "wb") as f:
        f.write(b"G1W1" + struct.pack("<I", len(ls)))
        for w, b in ls:
            f.write(struct.pack("<II", *w.shape) + w.astype("<f4").tobytes() + b.astype("<f4").tobytes())
    # Fixed input and expected output, for the Rust test.
    x = np.sin(np.arange(250) * .37) * .4
    with open(f"crates/go1-policy/src/{Path(sys.argv[2]).stem}_ref.txt", "w") as f:
        f.write(" ".join(f"{v:.6f}" for v in forward(ls, x)) + "\n")


if __name__ == "__main__":
    main()
