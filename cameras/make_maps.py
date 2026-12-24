"""Calibration files for `eye`, one per camera, from the factory data and a picture pair of each camera.

  python cameras/make_maps.py cameras.json pairs/ out/ --roll 0.009 --pitch -0.044

cameras.json: made by deploy/stereo/catalog.py from the robot's own files. pairs/: camera1.jpg to camera5.jpg, 1856 x 800,
taken while the robot stands or hangs still over a flat floor. roll, pitch: from `go1-watch` at that moment.

1. A small turn between the two lenses, fitted on the vertical error of matched points. The same turn also moves points
   sideways, and that is the distance: without it the cameras disagreed about the floor by up to 14 cm.
2. The mounting angle and height: the floor must be level, and at one height for all cameras. Measured with the matcher
   of `eye` itself (depth.cc), and the height on the floor within 1.3 m: another matcher put the front camera 5 cm off.
"""
import argparse
import json
from pathlib import Path
import struct
import subprocess
import tempfile

import cv2 as cv
import numpy as np

W, H, FX, FY = 464, 200, 220., 110.
USB = {1: "3.2", 2: "3.1", 3: "3.2", 4: "2", 5: "3"}


def turn(v):
    return cv.Rodrigues(np.asarray(v, float))[0]


def about(axis, a):
    return turn(np.eye(3)["xyz".index(axis)] * a)


# Camera to trunk, from Unitree's point_cloud_node.
P = np.pi
MOUNT = {1: about('x', P) @ about('y', P / 2) @ about('z', -P / 2),
         2: about('z', P) @ about('y', -P / 48) @ about('y', P) @ about('z', -P / 2),
         3: about('y', P) @ about('x', -(P / 2 - P / 16)),
         4: about('y', P) @ about('x', P / 2 - P / 16) @ about('z', P),
         5: about('x', P) @ about('z', -P / 2)}


def lenses(calibration):
    out = []
    for side in ("Left", "Right"):
        k, d, xi, r = [np.asarray(calibration[side + n], float) for n in ("IntrinsicMatrix", "DistortionCoefficients", "Xi", "Rotation")]
        if k.shape != (3, 3) or d.size != 4 or not np.allclose(r.T @ r, np.eye(3), atol=.001):
            raise ValueError("bad calibration")
        out.append((k, d.ravel(), xi.item(), r))
    return out


def rays(w, h, fx, fy):
    v, u = np.indices((h, w))
    return (u - (w - 1) / 2) / fx, (v - (h - 1) / 2) / fy


def project(lens, x, y, rot, zoom):
    """Pixel in the raw half picture of the ray (x, y, 1). Omnidirectional model with distortion."""
    k, (k1, k2, p1, p2), xi, r = lens
    q = np.stack((x, y, np.ones_like(x)), -1) @ turn(rot)
    if r[0, 0] < 0:  # stored upside down
        q = q * [-1, -1, 1]
    x, y, z = np.moveaxis(q @ r, -1, 0)
    n = z + xi * np.sqrt(x * x + y * y + z * z)
    x, y = x / n, y / n
    r2 = x * x + y * y
    a = 1 + k1 * r2 + k2 * r2 * r2
    xx, yy = x * a + 2 * p1 * x * y + p2 * (r2 + 2 * x * x), y * a + 2 * p2 * x * y + p1 * (r2 + 2 * y * y)
    return (1 + zoom) * (k[0, 0] * xx + k[0, 1] * yy) + k[0, 2], (1 + zoom) * k[1, 1] * yy + k[1, 2]


def views(raw, eyes, w, h, fx, fy, rot, zoom):
    """Left and right view. The right eye is the left half of the raw picture."""
    x, y = rays(w, h, fx, fy)
    r, l = np.hsplit(raw, 2)
    at = lambda *a: [m.astype(np.float32) for m in project(*a)]
    return cv.remap(l, *at(eyes[1], x, y, np.zeros(3), 0.), cv.INTER_LINEAR), cv.remap(r, *at(eyes[0], x, y, rot, zoom), cv.INTER_LINEAR)


def matches(left, right):
    p = cv.goodFeaturesToTrack(left, 1500, .004, 6)
    o = dict(winSize=(13, 13), maxLevel=3)
    q, a, e = cv.calcOpticalFlowPyrLK(left, right, p, None, **o)
    b, c, _ = cv.calcOpticalFlowPyrLK(right, left, q, None, **o)
    ok = ((a > 0) & (c > 0) & (e < 8) & (np.linalg.norm(b - p, axis=2) < .3))[:, 0]
    if ok.sum() < 150:
        raise ValueError("too few matched points: more light or texture is needed")
    return q[ok, 0], (q - p)[ok, 0, 1]


def fit_lenses(raw, eyes):
    rot, zoom, f = np.zeros(3), 0., 200.
    for _ in range(5):
        p, dy = matches(*views(raw, eyes, 464, 400, f, f, rot, zoom))
        x, y = (p - [231.5, 199.5]).T / f

        def height(v):
            q = np.stack((x, y, np.ones_like(x)), -1) @ turn(v[:3]).T
            return q[:, 1] / q[:, 2] * (1 - v[3]) * f
        a = np.stack([(height(d) - height(-d)) / 2e-4 for d in np.eye(4) * 1e-4], 1)
        ok = np.abs(dy) < 4
        for _ in range(5):
            t = np.linalg.lstsq(a[ok], -dy[ok], rcond=None)[0]
            e = np.abs(dy + a @ t)
            ok = e < max(.25, 3.7 * np.median(e))
        rot, zoom = cv.Rodrigues(turn(rot) @ turn(t[:3]))[0].ravel(), zoom + t[3]
    if np.linalg.norm(rot) > .02 or abs(zoom) > .01:
        raise ValueError(f"the lenses do not fit: {rot}, {zoom}")
    return rot, zoom, np.median(e)


def floor(left, right, up, fb, depth):
    """Floor plane as (normal, distance of the camera, m, part of the view): the plane with most points within 15 degrees of level."""
    d = np.frombuffer(subprocess.run([depth], input=left.tobytes() + right.tobytes(), stdout=subprocess.PIPE, check=True).stdout, "<u2").reshape(H, W) / 16.
    x, y = rays(W, H, FX, FY)
    ok = (d > .5) & (-(up[0] * x + up[1] * y + up[2]) > .1)
    g, d, rng, best = np.stack([x[ok], y[ok], np.ones(ok.sum())], 1), d[ok], np.random.default_rng(1), np.zeros(ok.sum(), bool)
    for _ in range(800):
        try:
            i = rng.choice(len(d), 3, False)
            t = np.linalg.solve(g[i], d[i])
        except np.linalg.LinAlgError:
            continue
        near = np.abs(g @ t - d) < .35
        if -t @ up > np.cos(np.radians(15)) * np.linalg.norm(t) and near.sum() > best.sum():
            best = near
    if best.mean() < .2:
        raise ValueError("no floor in view")
    t = np.linalg.lstsq(g[best], d[best], rcond=None)[0]
    n = -t / np.linalg.norm(t)
    q = g / d[:, None] * fb
    far = -q @ n
    near = (np.abs(far - fb / np.linalg.norm(t)) < .12) & (np.linalg.norm(q, axis=1) < 1.3)
    if near.sum() < 500:
        raise ValueError("too little floor near the camera")
    return n, np.median(far[near]), best.mean()


def write_map(path, number, eyes, fb, rot, zoom, mount, at):
    """The file that `eye` and go1d read: mounting, then for each eye the place of each pixel of the straight view."""
    x, y = rays(W, H, FX, FY)
    tables = []
    for lens, r, z, side in ((eyes[0], rot, zoom, 0), (eyes[1], np.zeros(3), 0., 928)):
        u, v = project(lens, x, y, r, z)
        u, v = np.round(np.clip(u, 0, 926.9) * 32).astype(int) + side * 32, np.round(np.clip(v, 0, 798.9) * 32).astype(int)
        tables.append((((v >> 5) * 1856 + (u >> 5)) << 10 | (v & 31) << 5 | u & 31).astype("<u4").tobytes())
    Path(path).write_bytes(struct.pack("<4sifff9f3f16s", b"EYE1", number, fb, FX, FY, *mount.ravel(), *at, USB[number].encode()) + b"".join(tables))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("catalog", type=Path); p.add_argument("pairs", type=Path); p.add_argument("out", type=Path)
    p.add_argument("--roll", type=float, required=True); p.add_argument("--pitch", type=float, required=True)
    a = p.parse_args()
    cams = json.loads(a.catalog.read_text())
    up = np.array([-np.sin(a.pitch), np.cos(a.pitch) * np.sin(a.roll), np.cos(a.pitch) * np.cos(a.roll)])
    found = {}
    tmp = tempfile.TemporaryDirectory()
    depth = str(Path(tmp.name) / "depth")
    subprocess.run(["c++", "-std=c++14", "-O2", str(Path(__file__).with_name("depth.cc")), "-o", depth], check=True)
    for i in MOUNT:
        c, raw = cams[str(i)], cv.imread(str(a.pairs / f"camera{i}.jpg"), cv.IMREAD_GRAYSCALE)
        if raw is None or raw.shape != (800, 1856):
            raise SystemExit(f"camera{i}.jpg: a picture of 1856 x 800 is needed")
        eyes, fb = lenses(c["calibration"]), FX * np.linalg.norm(c["calibration"]["Translation"]) / 1000
        rot, zoom, error = fit_lenses(raw, eyes)
        mount = MOUNT[i] @ np.diag([-1, -1, 1] if eyes[0][3][0, 0] < 0 else [1, 1, 1])
        n, far, part = floor(*views(raw, eyes, W, H, FX, FY, rot, zoom), mount.T @ up, fb, depth)
        axis = np.cross(mount @ n, up)
        s = np.linalg.norm(axis)
        fix = turn(axis / s * np.arcsin(s)) if s > 1e-9 else np.eye(3)
        at = np.array(c["translation_to_body_m"])
        found[i] = (eyes, fb, rot, zoom, fix @ mount, at, far - at @ up)
        print(f"camera {i}: lens turn {np.round(rot * 1000, 1)} mrad, error {error:.2f} px, floor {part:.0%} of the view, "
              f"mounting corrected by {np.degrees(np.arcsin(s)):.1f} deg, trunk {found[i][6] * 1000:.0f} mm above the floor")
    height = np.median([f[6] for f in found.values()])
    a.out.mkdir(exist_ok=True)
    for i, (eyes, fb, rot, zoom, mount, at, h) in found.items():
        write_map(a.out / f"camera{i}.map", i, eyes, fb, rot, zoom, mount, at + up * (h - height))
    print(f"trunk {height * 1000:.0f} mm above the floor (median); all cameras moved to it")


if __name__ == "__main__":
    main()
