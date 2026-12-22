"""Generate fixed front-camera remaps from a verified calibration and fit pair."""
import argparse
import struct
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from stereo_replay import calibration, fit_vertical, rectifier, rectify_map, tracks


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("calibration")
    parser.add_argument("fit")
    parser.add_argument("output")
    args = parser.parse_args()
    eyes, baseline = calibration(args.calibration)
    jpeg = np.frombuffer(Path(args.fit).read_bytes(), dtype=np.uint8)
    q, d = tracks(*rectifier(eyes, 464, 400, 200)(jpeg))
    correction = fit_vertical((q-[231.5, 199.5])/200, d[:, 1])
    with open(args.output, "wb") as file:
        file.write(struct.pack("<4sf", b"F232", baseline*1000))
        for eye, shift in zip(eyes, (correction, None)):
            for plane in rectify_map(eye, 232, 200, 110, 2, shift):
                file.write(plane.astype("<f4").tobytes())


if __name__ == "__main__":
    main()
