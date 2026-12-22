"""Read-only comparison of stock range with the corresponding filtered cloud.
Matching vendor stamps identify pairs only. They are not freshness evidence.
"""
from __future__ import print_function
import time
import numpy as np
from cloud_check import xyz

# Axis, floor exclusion half-width, distance from trunk origin to range origin.
GEOMETRY = {'face': (0, .20, .2747), 'left': (1, .20, .0826), 'right': (1, .15, .0826)}


def estimate(points, name):
    axis, band, origin = GEOMETRY[name]
    mask = np.abs(points[:, 2].astype(np.float64)+.30) > band
    values = points[mask, axis]
    if not len(values):
        return None
    d = (values if axis == 0 else np.abs(values)).min()
    # No eligible return is unknown. Never emulate the vendor's 2 m default.
    return float(np.float32(float(d)-origin)) if d < 2 else None


def main():
    import rospy
    from sensor_msgs.msg import PointCloud2, Range
    rospy.init_node('komatachi_range_audit', anonymous=True, disable_rosout=True)
    subs = []
    results = {}
    def observe(msg, key):
        if isinstance(msg, Range):
            value = msg.range
        else:
            try:
                value = estimate(np.frombuffer(xyz(msg), '<f4').reshape(-1, 3), key[0])
            except ValueError:
                value = None
        results[key][msg.header.stamp.to_nsec()] = value

    for cam, name in [('1','face'), ('3','left'), ('4','right')]:
        for prefix, kind in [('range_visual_', Range), ('point_cloud_', PointCloud2)]:
            key = (name, kind)
            results[key] = {}
            subs.append(rospy.Subscriber('/camera'+cam+'/'+prefix+name, kind, observe,
                                         key, queue_size=1, buff_size=262144))
    time.sleep(6)
    for sub in subs:
        sub.unregister()
    for name in sorted(GEOMETRY):
        a,b = results[name,PointCloud2].copy(),results[name,Range].copy()
        keys = set(a).intersection(b)
        pairs = [(a[k],b[k]) for k in keys if a[k] is not None and np.isfinite(b[k])]
        print(name, 'paired', len(keys), 'unknown', len(keys)-len(pairs),
              'unpaired', len(a)+len(b)-2*len(keys))
        if pairs:
            x,y = np.array(pairs).T
            print('max abs difference m', np.max(np.abs(x-y)), 'range m', y.min(), y.max())


if __name__ == '__main__':
    main()
