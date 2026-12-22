"""Local offline comparison. Inputs are raw 232x200 depth recordings."""
from __future__ import print_function
import subprocess
import sys
import time
import numpy as np
import terrain


class Frame(object):
    encoding, is_bigendian, width, height, step = '16UC1', False, 232, 200, 464
    frame_id = 'komatachi_front_optical'

    def __init__(self, path):
        with open(path, 'rb') as f:
            self.data = f.read()
        self.header = self.stamp = self

    def to_sec(self):
        return 1.


def main():
    old, new = sys.argv[1:3]
    frames = [Frame(f) for f in sys.argv[3:]]
    if not frames:
        raise ValueError('supply at least one depth frame')
    refs = {}
    for binary in (old, new, new, old):
        worker = subprocess.Popen([binary], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  bufsize=65536)
        elapsed = []
        try:
            for i in range(-6, 90):
                msg = frames[i % len(frames)]
                start = time.time()
                if binary == old:
                    payload = terrain.packet(msg, 1.)
                else:
                    terrain.validate(msg, 1.)
                    payload = msg.data
                worker.stdin.write(payload)
                worker.stdin.flush()
                grid = worker.stdout.read(6400)
                duration = time.time()-start
                if len(grid) != 6400 or grid != refs.setdefault(msg, grid):
                    raise ValueError('grid mismatch')
                if i >= 0:
                    elapsed.append(duration*1000)
        finally:
            worker.stdin.close()
            worker.stdout.close()
            if worker.wait():
                raise RuntimeError('worker failed')
        print(binary, 'median/p95 ms', np.percentile(elapsed, [50,95]))


if __name__ == '__main__':
    main()
