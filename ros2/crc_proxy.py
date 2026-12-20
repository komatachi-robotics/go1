#!/usr/bin/env python3
"""UDP relay for Go1 Air/Pro: rewrites the HighCmd CRC to the 'encrypted' form the
non-Edu firmware requires. Driver -> 127.0.0.1:8082 -> robot; state is relayed back unchanged."""
import socket, select, struct, sys
ROBOT = (sys.argv[1] if len(sys.argv) > 1 else "192.168.123.161", 8082)

def crc32_words(b):
    crc = 0xFFFFFFFF
    for (w,) in struct.iter_unpack("<I", b):
        for i in range(32):
            bit = 1 << (31 - i)
            msb = crc & 0x80000000
            crc = (crc << 1) & 0xFFFFFFFF
            if w & bit: msb ^= 0x80000000
            if msb: crc ^= 0x04C11DB7
    return crc

def enc(crc):
    d = struct.pack("<I", crc ^ 0xEDCAB9DE)
    return bytes((d[1], d[2], d[3], d[0]))

front = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); front.bind(("127.0.0.1", 8082))
back = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); back.bind(("0.0.0.0", 0))
client = None; cache = (None, None)
print("crc_proxy: 127.0.0.1:8082 ->", ROBOT, flush=True)
while True:
    r, _, _ = select.select([front, back], [], [])
    for s in r:
        if s is front:
            pkt, client = front.recvfrom(4096)
            if len(pkt) == 129:
                body = pkt[:124]
                if cache[0] != body: cache = (body, enc(crc32_words(body)))
                pkt = pkt[:125] + cache[1]
            back.sendto(pkt, ROBOT)
        else:
            pkt, _ = back.recvfrom(4096)
            if client: front.sendto(pkt, client)
