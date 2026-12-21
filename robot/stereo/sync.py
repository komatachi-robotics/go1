"""Align camera timestamps to Pi time. Never set the machine clock."""
import os
import socket
import struct
import sys
import time

PI = '192.168.123.161'
EPOCH = 2208988800


def unpack(data, start):
    sec, frac = struct.unpack_from('!II', data, start)
    return sec - EPOCH + frac / 4294967296.


def sample():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(.4)
        sock.connect((PI, 123))
        token = os.urandom(8)
        m1 = time.monotonic()
        t1 = time.time()
        sock.send(b'\x23' + bytes(39) + token)
        data = sock.recv(512)
        t4 = time.time()
        elapsed = time.monotonic()-m1
    if (len(data) < 48 or data[0] & 7 != 4 or data[0] >> 6 == 3 or
            not 1 <= data[1] < 16 or data[24:32] != token):
        raise ValueError("unusable time reply")
    t2, t3 = unpack(data, 32), unpack(data, 40)
    if t3 < t2 or elapsed > .02 or abs(t4-t1-elapsed) > .001:
        raise ValueError("slow sample or clock step")
    return elapsed, ((t2-t1)+(t3-t4))/2.


def main():
    previous = None
    while True:
        try:
            rtt, offset = sample()
            expiry = time.monotonic()+70
            print('offset=%.7f rtt=%.7f' % (offset, rtt), flush=True)
            if '--watch' not in sys.argv:
                return
            if previous is not None and abs(offset-previous) <= .005:
                with open('clock.new', 'w') as f:
                    f.write('%.9f %.6f\n' % (offset, expiry))
                os.replace('clock.new', 'clock')
            elif os.path.exists('clock'):
                os.unlink('clock')
            previous = offset
        except (ValueError, OSError) as exc:
            if '--watch' not in sys.argv:
                raise
            print(exc, file=sys.stderr)
        time.sleep(20)


if __name__ == '__main__':
    main()
