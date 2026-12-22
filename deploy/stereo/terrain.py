"""Pi ROS 1 camera-relative map. No control output. Requires Python 2.7 + NumPy."""
from __future__ import print_function
import struct
import subprocess
import sys
import time
import numpy as np


def validate(msg, now):
    if (msg.encoding != '16UC1' or msg.is_bigendian or msg.width != 232 or
            msg.height != 200 or msg.step != 464 or len(msg.data) != 92800 or
            msg.header.frame_id != 'komatachi_front_optical' or
            not -.005 <= now-msg.header.stamp.to_sec() <= .20):
        raise ValueError('bad or stale depth')


def packet(msg, now):
    """Reference projection for offline comparisons."""
    validate(msg, now)
    d = np.frombuffer(msg.data, '<u2').reshape(200, 232)
    v, u = np.nonzero(d)
    if not len(v) or d.max() > 1000 or d[v, u].min() < 200:
        raise ValueError('invalid depth')
    p = np.empty((len(v), 3), dtype='<f4')
    p[:, 0] = d[v, u]*.001
    p[:, 1] = p[:, 0]*(115.5-u)/110.
    p[:, 2] = p[:, 0]*(99.5-v)/110.
    return struct.pack('<I', len(p))+p.tobytes()


def main():
    import rospy
    from sensor_msgs.msg import Image
    rospy.init_node('komatachi_front_map', disable_rosout=True)
    pub = rospy.Publisher('/komatachi/front/grid_cm', Image, queue_size=1)
    worker = subprocess.Popen([sys.argv[1]], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              bufsize=65536)
    previous = [0]

    def observe(msg):
        stamp = msg.header.stamp.to_nsec()
        if stamp <= previous[0]:
            return
        try:
            validate(msg, time.time())
        except ValueError:
            return
        previous[0] = stamp
        try:
            worker.stdin.write(msg.data)
            worker.stdin.flush()
            grid = worker.stdout.read(6400)
            if len(grid) != 6400:
                raise IOError("short grid")
        except IOError:
            rospy.signal_shutdown("map worker failed")
            return
        if grid.count(b'\x00') == len(grid):
            return
        if not -.005 <= time.time()-msg.header.stamp.to_sec() <= .20:
            return
        out = Image()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'komatachi_front_forward_left_up'
        out.encoding = 'mono8'
        out.width = out.height = out.step = 80
        out.data = grid
        pub.publish(out)

    sub = rospy.Subscriber('/komatachi/front/depth_mm', Image, observe, queue_size=1,
                           buff_size=262144, tcp_nodelay=True)
    try:
        rospy.spin()
    finally:
        sub.unregister()
        worker.stdin.close()
        worker.wait()


if __name__ == '__main__':
    main()
