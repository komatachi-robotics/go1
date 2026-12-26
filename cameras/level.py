"""Correct the mounting of the cameras from a recording of the robot standing on a flat floor.

  python cameras/level.py points.bin robot.rec SHIFT maps/ out/ [corrected-points.bin]

The feet stand on the floor, and the joint angles say where the feet are: that is the true floor in the trunk frame. Each
camera must see it there. The error is a small turn and a height, and goes into the mounting of its calibration file.
make_maps.py had no such truth: its floor was only level, and at one height for all cameras.

points.bin: what the cameras sent (tools/points.py on the Pi). robot.rec: GO1_RECORD of go1-policy in the same run. The
robot stands still, walks a little and stands still again: both times must give nearly the same error. SHIFT: start of robot.rec on
the clock of points.bin, s.
"""
from pathlib import Path
import struct
import sys

import numpy as np

LINK, FOOT = .213, .023
PLACE = {(13, "far"): 1, (13, "near"): 2, (14, "left"): 3, (14, "right"): 4, (15, "near"): 5}


def points(path):
    """Per camera: time of each packet and its points, m, trunk frame."""
    b, o, out = Path(path).read_bytes(), 0, {}
    while o < len(b):
        t, host, _, n = struct.unpack_from("<dBBH", b, o)
        port, = struct.unpack_from(">H", b, o + 12)
        out.setdefault((host, port), []).append((t, np.frombuffer(b, "<i2", (n - 8) // 2, o + 22).reshape(-1, 3) / 1000))
        o += 14 + n
    return out


def camera(host, packets):
    """Number of the camera, from where it looks."""
    x, y = np.median(np.concatenate([p for _, p in packets])[:, :2], 0)
    return PLACE[host, "left" if host == 14 and y > 0 else "right" if host == 14 else "far" if x > .6 else "near"]


def stands(path):
    """For each time the robot stands still: seconds from the start of the recording, and the floor z = a x + b y + c."""
    b = Path(path).read_bytes()
    size = b.index(b"G1LS", 4)
    a = np.array([struct.unpack_from("<46f", b, i + 12) for i in range(0, len(b) - size + 1, size)])
    q, still = a[:, 10:22], np.convolve(np.abs(a[:, 22:34]).max(1), np.ones(100) / 100, "same") < .05
    good = still & (np.abs(a[:, 34:46]).max(1) > 3)
    edge = np.flatnonzero(np.diff(np.r_[0, good, 0].astype(int)))
    out = []
    for i, k in zip(edge[::2], edge[1::2]):
        if k - i < 350:
            continue
        feet = []
        for leg in range(4):
            h, t, c = q[i + 50:k - 50, 3 * leg:3 * leg + 3].mean(0)
            side, y, z = -1 if leg % 2 == 0 else 1, .08, -LINK * (np.cos(t) + np.cos(t + c))
            feet.append([(.1881 if leg < 2 else -.1881) - LINK * (np.sin(t) + np.sin(t + c)), side * (y + .04675) if h == 0 else side * (y * np.cos(h) + .04675) - z * np.sin(h),
                         side * y * np.sin(h) + z * np.cos(h) - FOOT])
        feet = np.array(feet)
        out.append((i / 500, k / 500, np.linalg.lstsq(np.c_[feet[:, :2], np.ones(4)], feet[:, 2], rcond=None)[0]))
    return out


def above(p, floor):
    return p[:, 2] - p[:, :2] @ floor[:2] - floor[2]


def error(p, floor, near=1.5):
    """Points near the camera within 15 cm of the floor, and their height over it."""
    p = p[np.hypot(p[:, 0], p[:, 1]) < near]
    e = above(p, floor)
    ok = np.abs(e) < .15
    return p[ok], e[ok]


def fit(p, e):
    """Height, slope forward and slope left of the floor that one camera sees: the largest flat piece."""
    a, rng, best = np.c_[np.ones(len(p)), p[:, :2]], np.random.default_rng(1), np.zeros(len(p), bool)
    for _ in range(600):
        i = rng.choice(len(p), 3, False)
        try:
            c = np.linalg.solve(a[i], e[i])
        except np.linalg.LinAlgError:
            continue
        near = np.abs(a @ c - e) < .015
        if np.abs(c[1:]).max() < .12 and near.sum() > best.sum():
            best = near
    return np.linalg.lstsq(a[best], e[best], rcond=None)[0]


def fixed(p, c):
    """A small turn about the trunk and a height: a rigid move, so the shape of things stays."""
    return p @ motion(c)[0].T + motion(c)[1]


def motion(c):
    b, l = -c[1], -c[2]
    r = np.array([[1, 0, -b], [0, 1, -l], [b, l, 1]])  # z falls by c1 x + c2 y
    u, _, v = np.linalg.svd(r)
    return u @ v, np.array([0, 0, -c[0]])


def main():
    cams, times = points(sys.argv[1]), stands(sys.argv[2])
    shift, src, out = float(sys.argv[3]), Path(sys.argv[4]), Path(sys.argv[5])
    first = min(v[0][0] for v in cams.values())
    parts = [(i + shift + .3, k + shift - .3, f) for i, k, f in times]
    print("stands still:", [(round(i, 1), round(k, 1)) for i, k, _ in parts])
    out.mkdir(exist_ok=True)
    corrected = {}
    for key, packets in sorted(cams.items()):
        n = camera(key[0], packets)
        seen = [error(np.concatenate([p for t, p in packets if i < t - first < k] or [np.zeros((0, 3))]), f) for i, k, f in parts]
        each = [fit(*s) if len(s[0]) > 100 else None for s in seen]
        c = fit(np.concatenate([s[0] for s in seen]), np.concatenate([s[1] for s in seen]))
        text = ["-" if e is None else f"{100 * e[0]:.1f} cm {np.degrees(e[1]):.1f} {np.degrees(e[2]):.1f} deg" for e in each]
        print(f"camera {n}: floor too high by {100 * c[0]:.1f} cm, slope {np.degrees(c[1]):.1f} forward {np.degrees(c[2]):.1f} left deg | each time: {text}")
        if abs(c[0]) > .12 or np.abs(c[1:]).max() > np.radians(5):
            raise SystemExit("too much for a mounting error: look at the camera")
        r, t = motion(c)
        b = bytearray((src / f"camera{n}.map").read_bytes())
        mount = np.array(struct.unpack_from("<9f", b, 20)).reshape(3, 3)
        struct.pack_into("<12f", b, 20, *(r @ mount).ravel(), *(r @ struct.unpack_from("<3f", b, 56) + t))
        (out / f"camera{n}.map").write_bytes(b)
        corrected[key] = c
    if len(sys.argv) > 6:  # the same recording as the corrected cameras would have sent it, for the example `sight`
        b, o = bytearray(Path(sys.argv[1]).read_bytes()), 0
        while o < len(b):
            n, port = struct.unpack_from("<H", b, o + 10)[0], struct.unpack_from(">H", b, o + 12)[0]
            p = np.frombuffer(bytes(b[o + 22:o + 14 + n]), "<i2").reshape(-1, 3) / 1000
            b[o + 22:o + 14 + n] = np.round(fixed(p, corrected[b[o + 8], port]) * 1000).astype("<i2").tobytes()
            o += 14 + n
        Path(sys.argv[6]).write_bytes(b)


if __name__ == "__main__":
    main()
