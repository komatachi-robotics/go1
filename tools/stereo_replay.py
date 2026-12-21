"""Go1 front stereo replay only. No device access, ROS, or control output.

Use full 1856x800 side-by-side JPEGs and cam1_calibFile.yaml. Output
disparities in rectified pixels, zero for unknown. Never infer free space.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
import struct
import subprocess
import time
from pathlib import Path

import cv2 as cv
import numpy as np


def calibration(path):
    fs = cv.FileStorage(str(path), cv.FILE_STORAGE_READ)
    if not fs.isOpened():
        raise ValueError("unreadable calibration")

    def eye(side):
        def read(name):
            a = fs.getNode(side + name).mat()
            if a is None or not np.isfinite(a).all():
                raise ValueError("invalid " + side + name)
            return a
        return (read("IntrinsicMatrix"), read("DistortionCoefficients").ravel(),
                read("Xi").item(), read("Rotation"))
    try:
        if fs.getNode("PositonNumber").mat().item() != 1:
            raise ValueError("expected Unitree front camera")
        baseline = float(np.linalg.norm(fs.getNode("Translation").mat())) / 1000.
        if not .020 <= baseline <= .030:
            raise ValueError("unexpected front baseline in mm")
        return (eye("Left"), eye("Right")), baseline
    finally:
        fs.release()


def basis(x, y):
    return np.stack((np.ones_like(x), x, y, x*y, x*x, y*y), axis=-1)


def fit_vertical(xy, dy):
    # Vertical correction only, in pixels at focal length 200. Fit on one
    # recording and evaluate separately. Never tune on the evaluation pair.
    a = basis(*xy.T)
    mask = np.abs(dy) < 5
    for _ in range(4):
        if mask.sum() < 40:
            raise ValueError("insufficient alignment features")
        b, _, rank, _ = np.linalg.lstsq(a[mask], dy[mask], rcond=1e-10)
        if rank < 6 or not np.isfinite(b).all():
            raise ValueError("degenerate alignment")
        mask = np.abs(a @ b - dy) < 1.25
    return b


def rectify_map(eye, width, height, focal, scale, correction):
    """Inverse unified omnidirectional projection with radial/tangential distortion."""
    if focal <= 0 or scale not in (1, 2):
        raise ValueError("invalid projection")
    k, (k1, k2, p1, p2), xi, rotation = eye
    v, u = np.indices((height, width))
    x, y = (u-(width-1)/2)/focal, (v-(height-1)/2)/focal
    if correction is not None:
        shift = basis(x, y) @ correction
        if not np.isfinite(shift).all() or np.max(np.abs(shift)) > 6:
            raise ValueError("excessive correction")
        y += shift/200
    # Unitree stores these front rectification matrices upside down.
    if rotation[0, 0] < 0:
        x, y = -x, -y
    x, y, z = (np.stack((x, y, np.ones_like(x)), axis=-1) @ rotation).transpose(2, 0, 1)
    denom = z + xi*np.sqrt(x*x+y*y+z*z)
    if not (denom > 0).all():
        raise ValueError("invalid optical rays")
    x, y = x/denom, y/denom
    r2 = x*x+y*y
    radial = 1 + k1*r2 + k2*r2*r2
    xx = x*radial + 2*p1*x*y + p2*(r2+2*x*x)
    yy = y*radial + 2*p2*x*y + p1*(r2+2*y*y)
    u = k[0, 0]*xx + k[0, 1]*yy + k[0, 2]
    v = k[1, 1]*yy + k[1, 2]
    return tuple(((a+.5)/scale-.5).astype('float32') for a in (u, v))


def rectifier(eyes, width, height, focal, correction=None, scale=1):
    # Calibrate each sensor in stored order before reversing the viewing order.
    maps = [cv.convertMaps(*rectify_map(eye, width, height, focal, scale, shift), cv.CV_16SC2)
            for eye, shift in zip(eyes, (correction, None))]
    mode = cv.IMREAD_GRAYSCALE

    def rectify(jpeg):
        frame = cv.imdecode(jpeg, mode)
        if frame is None or frame.shape != (800//scale, 1856//scale):
            raise ValueError("unexpected stereo JPEG dimensions")
        right, left = [cv.remap(a, m, f, cv.INTER_LINEAR)
                       for a, (m, f) in zip(np.hsplit(frame, 2), maps)]
        return left, right
    return rectify


def tracks(left, right):
    p = cv.goodFeaturesToTrack(left, 600, .01, 7)
    if p is None:
        raise ValueError("no image features")
    opts = dict(winSize=(11, 11), maxLevel=2)
    q, ok, err = cv.calcOpticalFlowPyrLK(left, right, p, None, **opts)
    back, reverse, _ = cv.calcOpticalFlowPyrLK(right, left, q, None, **opts)
    keep = (ok > 0) & (reverse > 0) & (err < 7) & (np.linalg.norm(back-p, axis=2) < .75)
    if keep.sum() < 40:
        raise ValueError("insufficient reversible tracks")
    return q[keep], (q-p)[keep]


def consistency(a, reverse):
    # OpenCV returns signed fixed-point disparities with 4 fractional bits.
    x = np.arange(a.shape[1], dtype=np.int16) - ((a+8) >> 4)
    other = reverse[np.arange(a.shape[0])[:, None], np.clip(x, 0, a.shape[1]-1)]
    good = (a > 0) & (x >= 0) & (other > 0) & (np.abs(a-other) <= 16)
    return np.where(good, a, 0).astype(np.float32) * (1./16)


def matcher(mode, count):
    if mode == 'bm':
        bm = cv.StereoBM_create(count, 9)
        bm.setUniquenessRatio(12)
        bm.setTextureThreshold(12)
    elif mode == 'sgbm':
        bm = cv.StereoSGBM_create(0, count, 5, P1=200, P2=800, uniquenessRatio=12,
                                  speckleWindowSize=40, speckleRange=1)
    else:
        raise ValueError("unknown matcher")

    def run(l, r):
        a = bm.compute(l, r)
        b = bm.compute(cv.flip(r, 1), cv.flip(l, 1))
        return consistency(a, b[:, ::-1])
    return run


def depth_metres(disparity, focal, baseline):
    # Axial depth assuming the calibration translation is in millimetres.
    # Stay inside the stock nominal range. Zero represents missing data.
    product = focal*baseline
    if not (baseline > 0 and focal > 0 and np.isfinite(product)):
        raise ValueError("invalid calibration")
    with np.errstate(invalid="ignore"):
        valid = (disparity >= product) & (disparity <= product/.2)
    return np.divide(product, disparity, where=valid, out=np.zeros_like(disparity, dtype=np.float32))


def xyz_payload(z, focal):
    """Camera-centred forward/left/up, no inferred body pose or odometry."""
    v, u = np.nonzero(z)
    if not 0 < len(u) <= 65536:
        raise ValueError("invalid point count")
    x = z[v, u]
    points = np.empty((len(x), 3), dtype='<f4')
    points[:, 0] = x
    points[:, 1] = x*((z.shape[1]-1)*.5-u)/focal
    points[:, 2] = x*((z.shape[0]-1)*.5-v)/focal
    return struct.pack('<I', len(x)) + points.tobytes()


def pipeline(frames, rectify, compute, cores=None, hz=0):
    """Overlap one next decode with the current stereo pair. Preserve order."""
    deadline = None

    def decode(frame):
        nonlocal deadline
        now = time.perf_counter()
        if not hz:
            return now, rectify(frame)
        # Measure from scheduled arrival, so any backlog counts as latency.
        if deadline is None:
            deadline = now
        start = deadline
        deadline += 1./hz
        if start > now:
            time.sleep(start-now)
        return start, rectify(frame)

    frames = iter(frames)
    first = next(frames, None)
    if first is None:
        return
    with ThreadPoolExecutor(max_workers=1) as decoder:
        if cores:
            # The Pi isolates CPUs 2 and 3. Linux may otherwise leave both
            # threads on one core. Pin only these benchmark threads.
            decoder.submit(os.sched_setaffinity, 0, {cores[0]}).result()
            os.sched_setaffinity(0, {cores[1]})
        pending = decoder.submit(decode, first)
        while pending is not None:
            start, pair = pending.result()
            frame = next(frames, None)
            pending = None if frame is None else decoder.submit(decode, frame)
            result = compute(*pair)
            yield result, time.perf_counter()-start


def throughput(tests, rounds, rectify, run, focal, baseline, cores, hz, worker=None):
    def compute(l, r):
        z = depth_metres(run(l, r), focal, baseline)
        grid = None
        if worker is not None:
            worker.stdin.write(xyz_payload(z, focal))
            worker.stdin.flush()
            grid = worker.stdout.read(6400)
            if len(grid) != 6400 or not any(grid):
                raise IOError("empty or incomplete height map")
        return z, grid

    refs = [compute(*rectify(t)) for t in tests]
    start = time.perf_counter()
    for i in range(rounds):
        compute(*rectify(tests[i % len(tests)]))
    serial_fps = rounds/(time.perf_counter()-start)
    if not all(np.count_nonzero(r[0]) for r in refs):
        raise ValueError("no valid depth")
    frames = (tests[i % len(tests)] for i in range(rounds+4))
    times, arrivals = [], []
    for i, (result, elapsed) in enumerate(pipeline(frames, rectify, compute, cores, hz)):
        now = time.perf_counter()
        reference = refs[i % len(tests)]
        if result[1] != reference[1] or not np.array_equal(result[0], reference[0]):
            raise ValueError("parallel output differs from serial reference")
        if i >= 3:
            arrivals.append(now)
        if i >= 4:
            times.append(elapsed*1000)
    print(json.dumps(dict(replay_frames=rounds, input_hz=hz, mapping=worker is not None,
                          over_33ms=sum(t > 1000/30 for t in times),
                          serial_fps=round(serial_fps, 2),
                          valid_pixels=[int(np.count_nonzero(r[0])) for r in refs],
                          fps=round(rounds/(arrivals[-1]-arrivals[0]), 2),
                          latency_ms=np.percentile(times, [50, 95, 99]).round(3).tolist(),
                          interval_p95_ms=round(float(np.percentile(np.diff(arrivals)*1000, 95)), 3))))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('calibration')
    parser.add_argument('fit')
    parser.add_argument('test', nargs='+')
    parser.add_argument('--rounds', type=int, default=20)
    parser.add_argument('--pipeline', action='store_true', help='two-stage BM replay with serial cross-check')
    parser.add_argument('--half-input', action='store_true', help='model the 928x400 input with JPEG re-encoding')
    parser.add_argument('--cores', nargs=2, type=int, help='Linux replay CPU IDs for decode and matching')
    parser.add_argument('--map-worker', help='path to the local Rust cloud_map example')
    parser.add_argument('--hz', type=int, choices=[0, 30], default=0, help='0 is unpaced')
    args = parser.parse_args()
    if (args.hz or args.map_worker) and not args.pipeline:
        parser.error("--hz and --map-worker require --pipeline")
    if args.cores and (not hasattr(os, "sched_getaffinity") or not args.pipeline or len(set(args.cores)) != 2 or
                       not set(args.cores) <= os.sched_getaffinity(0)):
        parser.error("choose two distinct available cores for pipeline replay")
    cv.setNumThreads(1)
    eyes, baseline = calibration(args.calibration)
    load = lambda path: np.frombuffer(Path(path).read_bytes(), dtype=np.uint8)
    fit = load(args.fit)
    tests = [load(p) for p in args.test]
    if any(np.array_equal(fit, t) for t in tests) or not 1 <= args.rounds <= 500:
        parser.error("use distinct fit/evaluation images and 1..500 rounds")
    base = rectifier(eyes, 464, 400, 200)
    q, delta = tracks(*base(fit))
    correction = fit_vertical((q-[231.5, 199.5])/200, delta[:, 1])
    aligned = rectifier(eyes, 464, 400, 200, correction)
    for t in tests:
        for label, fn in [('base', base), ('aligned', aligned)]:
            _, d = tracks(*fn(t))
            print(json.dumps(dict(stage=label, tracks=len(d),
                                  vertical_px=np.percentile(abs(d[:, 1]), [50, 95]).tolist(),
                                  positive_fraction=float(np.mean(d[:, 0] < 0)))))
    if args.half_input:
        # Synthetic workload only. Do not mix with native acquisition results.
        tests = [cv.imencode('.jpg', cv.resize(cv.imdecode(t, cv.IMREAD_GRAYSCALE),
                             (928, 400), interpolation=cv.INTER_AREA), [cv.IMWRITE_JPEG_QUALITY, 90])[1]
                 for t in tests]
    if args.pipeline:
        rectify = rectifier(eyes, 232, 200, 110, correction, 2 if args.half_input else 1)
        worker = None
        if args.map_worker:
            worker = subprocess.Popen([args.map_worker], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        try:
            throughput(tests, args.rounds, rectify, matcher('bm', 16), 110, baseline,
                       args.cores, args.hz, worker)
        finally:
            if worker:
                worker.stdin.close()
                if worker.wait() != 0:
                    raise RuntimeError("map worker failed")
        return
    for w, h, f, count in [(232, 200, 110, 16), (320, 256, 150, 32), (464, 400, 200, 32)]:
        rectify = rectifier(eyes, w, h, f, correction, 2 if args.half_input else 1)
        for mode in ('bm', 'sgbm'):
            run = matcher(mode, count)
            timings, valid = [], []
            for i in range(-2, args.rounds):
                jpeg = tests[i % len(tests)]
                start = time.perf_counter()
                pair = rectify(jpeg)
                mid = time.perf_counter()
                d = run(*pair)
                end = time.perf_counter()
                if i >= 0:
                    timings.append([(mid-start)*1000, (end-mid)*1000, (end-start)*1000])
                    valid.append(np.count_nonzero(d))
            print(json.dumps(dict(mode=mode, size=[w, h],
                                  median_ms=np.median(timings, axis=0).round(3).tolist(),
                                  p95_ms=round(float(np.percentile(timings, 95, axis=0)[2]), 3),
                                  matched=int(np.median(valid)))))


if __name__ == '__main__':
    main()
