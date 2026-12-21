"""One ten-second chin measurement on an idle camera. Does not stop services."""
import argparse
from contextlib import contextmanager
import fcntl
import os
from pathlib import Path
import struct
import subprocess

PORT = '/dev/v4l/by-path/platform-70090000.xusb-usb-0:3.1:1.0-video-index0'
AUTO, EXPOSURE, GAIN = 0x9a0901, 0x9a0902, 0x980913


class Controls:
    def __init__(self, device):
        self.device = device

    def get(self, control):
        data = bytearray(struct.pack('=Ii',control,0))
        fcntl.ioctl(self.device,0xc008561b,data)  # VIDIOC_G_CTRL
        return struct.unpack('=Ii',data)[1]

    def set(self, control, value):
        fcntl.ioctl(self.device,0xc008561c,struct.pack('=Ii',control,value))  # VIDIOC_S_CTRL


@contextmanager
def fixed_light(controls):
    # These are observed UVC control values on this sensor, not calibrated times.
    before = tuple(controls.get(c) for c in (AUTO,EXPOSURE,GAIN))
    if before[0] != 3:
        raise RuntimeError('expected automatic exposure')
    try:
        controls.set(AUTO,1)
        controls.set(GAIN,255)
        controls.set(EXPOSURE,7200)
        if tuple(controls.get(c) for c in (AUTO,EXPOSURE,GAIN)) != (1,7200,255):
            raise RuntimeError('camera refused requested controls')
        yield
    finally:
        try:
            controls.set(GAIN,before[2])
        finally:
            try:
                controls.set(EXPOSURE,before[1])
            finally:
                controls.set(AUTO,before[0])
        if tuple(controls.get(c) for c in (AUTO,EXPOSURE,GAIN)) != before:
            raise RuntimeError('camera control restoration failed')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('native',type=Path)
    parser.add_argument('profile',type=Path)
    args = parser.parse_args()
    command = [str(args.native.resolve()),'--probe','2',str(args.profile.resolve())]
    subprocess.check_call(command,timeout=4)
    if os.stat('.').st_uid != os.getuid() or os.stat('.').st_mode & 0o077:
        raise RuntimeError('use a private directory for calibration samples')
    if any(Path('.').glob('sample-*.jpg')):
        raise RuntimeError('use an empty sample directory')
    if subprocess.run(['fuser',PORT]).returncode != 1:
        raise RuntimeError('camera in use')
    command[1] = '--measure'
    with open(PORT,'r+b',buffering=0) as device:
        with fixed_light(Controls(device)):
            subprocess.check_call(command,timeout=17)


if __name__ == '__main__':
    main()
