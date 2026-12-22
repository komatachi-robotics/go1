"""Summarize accepted frames in a native --measure CSV. See stderr for startup drops."""
import sys
import numpy as np


def summarize(stream):
    header = 'sequence,capture_us,ready_us,compute_us,valid_pixels'
    if stream.readline().strip() != header:
        raise ValueError('unexpected measurement header')
    data = np.loadtxt(stream, delimiter=',', dtype=np.int64, ndmin=2)
    if len(data) < 2 or data.shape[1] != 5:
        raise ValueError('need at least two complete frames')
    seq, capture, ready, compute, pixels = data.T
    gap = np.diff(capture)
    age = ready - capture
    if (np.any(data < 0) or np.any(np.diff(seq) <= 0) or np.any(gap <= 0)
            or np.any(np.diff(ready) <= 0) or np.any(age < compute)
            or np.any(age > 150000) or np.any(pixels > 232*200)):
        raise ValueError('invalid sequence, timing or pixel count')
    return dict(frames=len(seq), missing_between=int(seq[-1]-seq[0]+1-len(seq)),
                steady_fps=round(1e6/gap.mean(),2), max_gap_ms=gap.max()/1000,
                age_ms_p50_p95=np.percentile(age/1000,[50,95]).round(2).tolist(),
                compute_ms_p50_p95=np.percentile(compute/1000,[50,95]).round(2).tolist(),
                median_coverage_pct=round(float(np.median(pixels))/464,2))


if __name__ == '__main__':
    import json
    print(json.dumps(summarize(sys.stdin),indent=2))
