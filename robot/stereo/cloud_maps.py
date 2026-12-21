"""Per-camera synchronized diagnostic grids on the Pi. No motion interface."""
import subprocess
import sys
import threading
import time
from cloud_check import xyz, packet, Stream, clock


def main():
    import rospy
    from sensor_msgs.msg import PointCloud2, Image
    rospy.init_node('komatachi_cloud_maps', disable_rosout=True)
    names = ('face', 'left', 'right')
    streams = {n: Stream() for n in names}
    pubs = {n: rospy.Publisher('/komatachi/terrain/'+n, Image, queue_size=1) for n in names}
    lock = threading.Lock()
    worker = subprocess.Popen([sys.argv[1]], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              bufsize=65536)

    def receive(msg, name):
        with lock:
            stamp = msg.header.stamp
            if not -.005 <= time.time()-stamp.to_sec() <= .20:
                return
            try:
                points = xyz(msg)
                now = clock()
                # A restarted ROS publisher can reset sequence numbers. Require
                # a gap plus a fresh, advancing capture stamp before reacquiring.
                stream = streams[name]
                if (stream.stamp is not None and not stream.live(now)
                        and stamp.to_nsec() > stream.stamp and points != stream.data):
                    streams[name] = Stream()
                if not streams[name].accept(msg.header.seq, stamp.to_nsec(), now, points):
                    return
                worker.stdin.write(packet(points))
                worker.stdin.flush()
                grid = worker.stdout.read(6400)
                if len(grid) != 6400:
                    raise IOError('short map')
            except ValueError:
                return
            except IOError:
                rospy.signal_shutdown("map worker failed")
                return
            if grid.count(b'\x00') == 6400 or not -.005 <= time.time()-stamp.to_sec() <= .20:
                return
            out = Image()
            out.header.stamp = stamp
            out.header.frame_id = 'trunk'
            out.width = out.height = out.step = 80
            out.encoding = 'mono8'
            out.data = grid
            pubs[name].publish(out)

    subs = [rospy.Subscriber('/komatachi/aligned/'+n, PointCloud2, receive, n,
                             queue_size=1, buff_size=262144, tcp_nodelay=True) for n in names]
    try:
        rospy.spin()
    finally:
        for sub in subs:
            sub.unregister()
        with lock:
            worker.stdin.close()
        worker.wait()


if __name__ == '__main__':
    main()
