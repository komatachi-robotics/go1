"""Report axial depth error on a measured, fronto-parallel target patch."""
import argparse
import json
from pathlib import Path

import numpy as np


def audit(data, roi, target_mm):
    x, y, w, h = roi
    if not (0 <= x < x+w <= 232 and 0 <= y < y+h <= 200 and
            np.isfinite(target_mm) and target_mm > 0 and len(data) == 92800):
        raise ValueError("invalid ROI, frame length or measured distance")
    patch = np.frombuffer(data, '<u2').reshape(200, 232)[y:y+h, x:x+w]
    valid = patch[patch != 0].astype(float)
    if not len(valid) or valid.min() < 50 or valid.max() > 1000:
        raise ValueError("no usable depth or out-of-range values in patch")
    error = valid-target_mm
    return dict(target_mm=float(target_mm), pixels=len(valid), coverage=len(valid)/patch.size,
                median_bias_mm=float(np.median(error)),
                p95_abs_error_mm=float(np.percentile(np.abs(error), 95)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('depth', type=Path, nargs='+')
    parser.add_argument('--roi', type=int, nargs=4, required=True, metavar=('X','Y','W','H'))
    parser.add_argument('--target-mm', type=float, required=True)
    args = parser.parse_args()
    for path in args.depth:
        print(json.dumps(dict(frame=path.name, **audit(path.read_bytes(), args.roi, args.target_mm))))
