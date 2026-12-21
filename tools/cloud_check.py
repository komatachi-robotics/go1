"""Bounded ROS 1 diagnostic. Subscribe only, never publish maps or commands.
Python 2.7 compatible for the Pi's ROS Kinetic installation.
"""
from __future__ import print_function
import json
import os
import struct
import subprocess
import sys
import threading
import time

import numpy as np

TOPICS = {
    "face": "/camera1/point_cloud_face",
    "left": "/camera3/point_cloud_left",
    "right": "/camera4/point_cloud_right",
}
# POSIX times() elapsed time is independent of wall clock changes on Linux.
clock = getattr(time, "monotonic", lambda: os.times()[4])


def xyz(msg):
    n = msg.width * msg.height
    if (msg.header.frame_id != "trunk" or msg.is_bigendian or msg.height != 1
            or not 1 <= n <= 65536 or msg.point_step != 32
            or msg.row_step != n*32 or len(msg.data) != n*32):
        raise ValueError("unexpected Go1 frame or layout")
    fields = sorted((f.name, f.offset, f.datatype, f.count)
                    for f in msg.fields if f.name in ("x", "y", "z"))
    if fields != [("x", 0, 7, 1), ("y", 4, 7, 1), ("z", 8, 7, 1)]:
        raise ValueError("unexpected point fields")
    points = np.ndarray((n, 3), dtype="<f4", buffer=msg.data, strides=(32, 4))
    if not np.isfinite(points).all():
        raise ValueError("nonfinite XYZ")
    return points.tobytes()


def packet(data):
    return struct.pack("<I", len(data)//12) + data


class Stream(object):
    def __init__(self):
        self.seq = self.stamp = self.last = self.data = None
        self.max_gap = 0.
        self.reasons = {}
        self.cells = []
        self.skew = None
        self.previous = None
        self.overlap = []
        self.changes = []

    def measure(self, grid):
        # Only compare cells observed in both frames. Zero means unknown.
        current = np.frombuffer(grid, dtype=np.uint8)
        self.cells.append(int(np.count_nonzero(current)))
        if self.previous is not None:
            shared = (current > 0) & (self.previous > 0)
            self.overlap.append(int(np.count_nonzero(shared)))
            delta = current[shared].astype(np.int16) - self.previous[shared]
            self.changes.extend(np.abs(delta).tolist())
        self.previous = current

    def reject(self, reason):
        self.reasons[reason] = self.reasons.get(reason, 0) + 1
        return False

    def accept(self, seq, stamp, now, data):
        if self.seq is not None and not 0 < (seq-self.seq) % (1 << 32) < (1 << 31):
            return self.reject("sequence")
        if stamp <= 0 or (self.stamp is not None and stamp <= self.stamp):
            return self.reject("timestamp")
        if self.last is not None and now < self.last:
            return self.reject("arrival_order")
        self.seq, self.stamp = seq, stamp
        if data == self.data:
            return self.reject("unchanged_xyz")
        if self.last is not None:
            self.max_gap = max(self.max_gap, now-self.last)
        self.last, self.data = now, data
        return True

    def live(self, now):
        return self.last is not None and 0 <= now-self.last <= .5


def main():
    import rospy
    from sensor_msgs.msg import PointCloud2
    rospy.init_node("go1_cloud_check", anonymous=True, disable_rosout=True)
    streams = {k: Stream() for k in TOPICS}
    lock = threading.Lock()
    worker = subprocess.Popen([sys.argv[1]], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              bufsize=65536)
    errors = []

    def observe(msg, name):
        now = clock()
        with lock:
            if errors or worker.stdin.closed:
                return
            s = streams[name]
            try:
                data = xyz(msg)
                stamp = msg.header.stamp
                if not s.accept(msg.header.seq, stamp.to_nsec(), now, data):
                    return
                s.skew = int(time.time()-stamp.to_sec())
                worker.stdin.write(packet(data))
                worker.stdin.flush()
                grid = worker.stdout.read(6400)
                if len(grid) != 6400:
                    raise IOError("short map")
                s.measure(grid)
            except ValueError as exc:
                s.reject(str(exc))
            except IOError as exc:
                errors.append(str(exc))

    subs = []
    try:
        subs = [rospy.Subscriber(topic, PointCloud2, observe, name, queue_size=1,
                                 buff_size=4*1024*1024) for name, topic in TOPICS.items()]
        start = clock()
        time.sleep(10)
    finally:
        for sub in subs:
            sub.unregister()
        with lock:
            worker.stdin.close()
        if worker.wait() or errors:
            raise RuntimeError("cloud map failed: %s" % errors)
    now = clock()
    report = {}
    ok = True
    for name, s in streams.items():
        valid = (s.live(now) and s.max_gap <= .5 and not s.reasons
                 and len(s.cells) >= 2 and min(s.cells) > 0)
        ok = ok and valid
        report[name] = dict(frames=len(s.cells), rejected=sum(s.reasons.values()), reasons=s.reasons,
                            hz=round(len(s.cells)/(now-start), 2),
                            max_gap_ms=round(1000*s.max_gap),
                            host_minus_source_s=s.skew,
                            median_known_cells=float(np.median(s.cells)) if s.cells else 0,
                            median_shared_cells=float(np.median(s.overlap)) if s.overlap else None,
                            p95_abs_change_cm=float(np.percentile(s.changes, 95)) if s.changes else None,
                            stream_check=bool(valid))
    print(json.dumps(dict(diagnostic_only=True, cameras=report), sort_keys=True))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
