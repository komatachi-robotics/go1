"""Validate --timed records against Pi wall time. One pipe per camera."""
import argparse
import struct
import sys
import time

HEADER = struct.Struct('<4sIIIqq')
FRAME = 92800


class Stream:
    def __init__(self,camera):
        if camera not in range(1,6):
            raise ValueError('bad camera')
        self.camera = camera
        self.last = None

    def accept(self,record,now_us):
        if len(record)!=HEADER.size+FRAME:
            raise ValueError('truncated record')
        magic,camera,seq,size,capture,stamp = HEADER.unpack_from(record)
        if magic!=b'KTD1' or size!=FRAME or camera!=self.camera:
            raise ValueError('invalid depth header')
        if capture<=0 or stamp<=0 or not -5000 <= now_us-stamp <= 200000:
            raise ValueError('invalid capture time')
        if self.last:
            prev,local,pi = self.last
            if (not 0 < (seq-prev)%2**32 < 2**31 or capture<=local or stamp<=pi
                    or abs((stamp-pi)-(capture-local))>5000):
                raise ValueError('repeated or discontinuous frame')
        self.last = seq,capture,stamp
        return memoryview(record)[HEADER.size:]


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('camera',type=int)
    stream = Stream(parser.parse_args().camera)
    while True:
        packet = sys.stdin.buffer.read(HEADER.size+FRAME)
        if not packet:
            break
        depth = stream.accept(packet,int(time.time()*1e6))
        sys.stdout.buffer.write(depth)
        sys.stdout.buffer.flush()
