"""Subscribe only. Test two camera-relative mappers on identical live inputs.
A sparse rendering of filtered trunk points cannot validate stereo accuracy.
"""
from __future__ import print_function
import subprocess
import threading
import time
import numpy as np
from cloud_check import xyz, Stream, clock
import terrain


def raster(points):
    # Front camera translation from the archived extrinsics. Keep the
    # nearest return when multiple points land on one rectified ray.
    x,y,z = (points - [.28,.010,.0536]).T
    keep = (x >= .2) & (x <= 1.)
    x = x[keep]
    u = np.rint(115.5 - 110*y[keep]/x)
    v = np.rint(99.5 - 110*z[keep]/x)
    inside = (0 <= u) & (u < 232) & (0 <= v) & (v < 200)
    depth = np.full((200,232), 65535, dtype='<u2')
    np.minimum.at(depth, (v[inside].astype(int),u[inside].astype(int)),
                  np.rint(x[inside]*1000).astype('<u2'))
    depth[depth == 65535] = 0
    return depth


def main():
    import rospy
    from sensor_msgs.msg import PointCloud2, Image
    rospy.init_node('komatachi_compare', anonymous=True, disable_rosout=True)
    stream = Stream()
    stats, errors = [], []
    lock = threading.Lock()
    closed = threading.Event()
    workers = [subprocess.Popen([path], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                bufsize=65536) for path in
               ('./front_map','../releases/cloud-check-v3/cloud_map','./candidate/examples/cloud_map')]

    def observe(msg):
        with lock:
            if errors or closed.is_set():
                return
            try:
                stamp = msg.header.stamp
                if not -.005 <= time.time()-stamp.to_sec() <= .20:
                    raise ValueError('stale input')
                data = xyz(msg)
                if not stream.accept(msg.header.seq,stamp.to_nsec(),clock(),data):
                    return
                depth = raster(np.frombuffer(data,'<f4').reshape(-1,3))
                frame = Image()
                frame.header.stamp = stamp
                frame.header.frame_id = 'komatachi_front_optical'
                frame.width,frame.height,frame.step = 232,200,464
                frame.encoding = '16UC1'
                frame.data = depth.tobytes()
                grids, costs = [], []
                for i,worker in enumerate(workers):
                    start = time.time()
                    if i == 0:
                        terrain.validate(frame,start)
                        payload = frame.data
                    else:
                        payload = terrain.packet(frame,start)
                    worker.stdin.write(payload)
                    worker.stdin.flush()
                    grids.append(worker.stdout.read(6400))
                    costs.append((time.time()-start)*1000)
                if len(grids[0]) != 6400 or len(set(grids)) != 1 or not any(bytearray(grids[0])):
                    raise RuntimeError('invalid or mismatched grid')
                stats.append(costs+[np.count_nonzero(depth),np.count_nonzero(np.frombuffer(grids[0],np.uint8))])
            except Exception as exc:
                errors.append(str(exc))
    sub = rospy.Subscriber('/komatachi/aligned/face',PointCloud2,observe,
                           queue_size=1,buff_size=262144,tcp_nodelay=True)
    try:
        time.sleep(15)
    finally:
        closed.set()
        sub.unregister()
        with lock:
            for worker in workers:
                worker.stdin.close()
                worker.wait()
    print('compared',len(stats),'errors',errors,'rejects',stream.reasons)
    if errors or not stats:
        raise RuntimeError('incomplete live comparison')
    print('median/p95 native_ms reference_ms candidate_ms pixels cells',np.percentile(stats,[50,95],axis=0))


if __name__ == '__main__':
    main()
