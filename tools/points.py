"""On the Pi, as root: keep what the cameras send to go1d, for cameras/level.py and the example `sight` of go1-nav.

  sudo python3 points.py SECONDS points.bin

It only listens: go1d gets every packet as before. Each record: time (f64), last byte of the sender's address, 0,
length (u16), sender's port (u16, big endian), then the packet of go1-proto/src/points.rs.
"""
import socket
import struct
import sys
import time

PORT = 8015
s = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(0x0800))
s.bind(("eth0", 0))
s.settimeout(.5)
s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 << 20)
end, n = time.time() + float(sys.argv[1]), 0
with open(sys.argv[2], "wb") as out:
    while time.time() < end:
        try:
            b = s.recv(65535)
        except socket.timeout:
            continue
        i = 14 + (b[14] & 15) * 4
        if b[23] != 17 or struct.unpack_from(">H", b, i + 2)[0] != PORT:
            continue
        p = b[i + 8:i + struct.unpack_from(">H", b, i + 4)[0]]
        out.write(struct.pack("<dBBH", time.time(), b[29], 0, len(p)) + b[i:i + 2] + p)
        n += 1
print(n, "packets")
