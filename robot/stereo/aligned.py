"""Publish time-aligned copies of stock point clouds, never overwrite originals."""
import glob
import os
import sys
import time

TOPICS = {'1': 'face', '3': 'left', '4': 'right', '5': 'rearDown'}


def sdk_offset(cam):
    # The vendor launcher passes the offset as the last command-line argument.
    offsets = []
    for path in glob.glob('/proc/[0-9]*/cmdline'):
        try:
            with open(path, 'rb') as f:
                args = f.read(2048).rstrip(b'\0').split(b'\0')
            if (len(args)==4 and os.path.basename(args[0]) in (b'point_cloud_node', b'front')
                    and args[2]==('camera'+cam).encode('ascii')):
                offsets.append(float(args[3]))
        except (IOError, ValueError):
            continue
    return offsets[0] if len(offsets) == 1 else None


def correction():
    try:
        with open('clock') as f:
            delta, expires = map(float, f.read().split())
        with open('/proc/uptime') as f:
            now = float(f.read().split()[0])
        if 0 < expires-now <= 71:
            return delta
    except (IOError, ValueError, IndexError):
        pass
    return None


def aligned(stamp, applied, delta, now):
    if applied is None or delta is None:
        return None
    local = stamp-applied
    if not -.005 <= now-local <= .35:
        return None
    return local+delta


def main():
    import rospy
    from sensor_msgs.msg import PointCloud2
    rospy.init_node('komatachi_aligned', anonymous=True, disable_rosout=True)
    pubs = {}
    subs = []
    state = {}
    for cam in sys.argv[1:]:
        pubs[cam] = rospy.Publisher('/komatachi/aligned/'+TOPICS[cam], PointCloud2, queue_size=1)

    def receive(msg, cam):
        if not pubs[cam].get_num_connections():
            return
        stamp = aligned(msg.header.stamp.to_sec(), state.get(cam), correction(), time.time())
        if stamp is None:
            return
        msg.header.stamp = rospy.Time.from_sec(stamp)
        pubs[cam].publish(msg)

    try:
        while not rospy.is_shutdown():
            for cam in pubs:
                state[cam] = sdk_offset(cam)
                if pubs[cam].get_num_connections() and cam not in [c for c,s in subs]:
                    sub = rospy.Subscriber('/camera'+cam+'/point_cloud_'+TOPICS[cam],
                                           PointCloud2, receive, cam, queue_size=1, tcp_nodelay=True)
                    subs.append((cam, sub))
            time.sleep(2)
    finally:
        for _,sub in subs:
            sub.unregister()


if __name__ == '__main__':
    main()
