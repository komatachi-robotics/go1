"""Read-only comparison of two cloud_map workers on identical live ROS data."""
from __future__ import print_function
import subprocess
import sys
import threading
import time
import numpy as np
from cloud_check import xyz, packet


def main():
    import rospy
    from sensor_msgs.msg import PointCloud2
    if len(sys.argv)!=3:
        raise SystemExit('expected reference and candidate paths')
    rospy.init_node('komatachi_cloud_compare', anonymous=True, disable_rosout=True)
    names = ('face','left','right')
    data = {n:[] for n in names}
    errors = []
    workers = []
    subs = []
    lock = threading.Lock()
    done = threading.Event()

    def compare(msg,name):
        with lock:
            if done.is_set():
                return
            try:
                if not -.005 <= time.time()-msg.header.stamp.to_sec() <= .20:
                    return
                payload = packet(xyz(msg))
                times = [0.,0.]
                grids = [None,None]
                first = len(data[name])%2
                for i in [first,1-first]:
                    w = workers[i]
                    start = time.time()
                    w.stdin.write(payload)
                    w.stdin.flush()
                    grids[i] = w.stdout.read(6400)
                    times[i] = (time.time()-start)*1000
                if len(grids[0])!=6400 or grids[0]!=grids[1]:
                    raise RuntimeError('invalid or mismatched grid')
                data[name].append(times)
            except Exception as exc:
                errors.append(str(exc))
                done.set()

    try:
        for path in sys.argv[1:]:
            workers.append(subprocess.Popen([path], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                            bufsize=65536))
        for name in names:
            subs.append(rospy.Subscriber('/komatachi/aligned/'+name,PointCloud2,compare,name,
                                         queue_size=1,buff_size=262144,tcp_nodelay=True))
        done.wait(15)
    finally:
        done.set()
        for sub in subs:
            sub.unregister()
        with lock:
            for worker in workers:
                worker.stdin.close()
                if worker.wait():
                    errors.append('worker failed')
    if errors or any(len(data[n])<30 for n in names):
        raise RuntimeError((errors, {n:len(data[n]) for n in names}))
    for n in names:
        print(n,len(data[n]),'median/p95 ms, reference then candidate',
              np.percentile(data[n],[50,95],axis=0))


if __name__ == '__main__':
    main()
