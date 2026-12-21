"""Align camera timestamps to Pi time. Never set the machine clock."""
import os
import socket
import struct
import sys
import time

PI = '192.168.123.161'
EPOCH = 2208988800
# At the measured startup slew (~0.5 ms/s), a 20 s interval exceeds
# the agreement limit even with perfect samples. Keep the 5 ms gate.
REFRESH_SECONDS = 9
BACKOFF_SECONDS = 32


def next_delay(previous, offset, elapsed):
    # Return to the normal cadence after the boot-time slew settles.
    if not agrees(previous, offset):
        return 2
    if elapsed >= 8 and abs(offset-previous) / elapsed < .0001:
        return 20
    return REFRESH_SECONDS


def agrees(previous, offset):
    return previous is not None and abs(offset-previous) <= .005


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


def ram_clock(runtime):
    # Existing C++ and Python readers open ./clock. Only create the
    # symlink once. The sample itself must never survive a reboot.
    path = os.path.join(runtime, 'komatachi-clock')
    if not os.path.islink('clock') or os.readlink('clock') != path:
        name = 'clock.link.%d' % os.getpid()
        os.symlink(path, name)
        os.replace(name, 'clock')
    return path


def invalidate(path):
    try:
        os.unlink(path)
    except FileNotFoundError:
        pass


def main():
    watch = '--watch' in sys.argv
    if watch:
        path = ram_clock(os.environ['XDG_RUNTIME_DIR'])
        invalidate(path)
    previous = None
    last_sample = 0.
    while True:
        try:
            rtt, offset = sample()
            now = time.monotonic()
            expiry = now+70
            if not watch:
                print('offset=%.7f rtt=%.7f' % (offset, rtt), flush=True)
                return
            delay = next_delay(previous, offset, now-last_sample)
            if agrees(previous, offset):
                with open(path+'.new', 'w') as f:
                    f.write('%.9f %.6f\n' % (offset, expiry))
                os.replace(path+'.new', path)
            else:
                invalidate(path)
            previous, last_sample = offset, now
        except (ValueError, OSError) as exc:
            if not watch:
                raise
            invalidate(path)
            previous = None
            delay = BACKOFF_SECONDS
            print(exc, file=sys.stderr)
        time.sleep(delay)


if __name__ == '__main__':
    main()
