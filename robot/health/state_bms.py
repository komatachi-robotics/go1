"""Bounded passive Go1 battery observation on Linux. No UDP endpoint or commands."""
import json
import socket
import struct
import time


def observe(ip):
    """Decode an IPv4 datagram from an AF_PACKET/SOCK_DGRAM listener."""
    if len(ip) < 31 or ip[0] != 0x45 or ip[9] != 17 or ip[28:30] != b'\xfe\xef':
        return None
    if (int.from_bytes(ip[2:4],'big') != len(ip) or
            int.from_bytes(ip[6:8],'big') & 0x3fff or
            int.from_bytes(ip[24:26],'big') != len(ip)-20):
        return None
    source = ip[12:16]
    port = int.from_bytes(ip[20:22],'big')
    n = len(ip)-28
    if source == bytes([192,168,123,10]) and port == 8007 and n in (807,820) and ip[30] == 255:
        offset, scale, fmt, kind = 715, 32, '10B', 'LowState'
    elif source == bytes([192,168,123,161]) and port == 8082 and n == 1087 and ip[30] in (0x00,0xee):
        offset, scale, fmt, kind = 835, 1, '10H', 'HighState'
    else:
        return None
    fields = struct.unpack_from('<4BiH4b'+fmt,ip,28+offset)
    major, minor, status, soc, current, cycles = fields[:6]
    cells = [v*scale for v in fields[10:]]
    if soc > 100:
        return dict(source=kind,error='invalid SOC')
    if not any(fields):
        return dict(source=kind,error='empty BMS')
    valid = not any(cells[6:]) and all(1500 <= c <= 5000 for c in cells[:6])
    return dict(source=kind,version=[major,minor],status=status,soc=soc,
                current_ma=current,cycles=cycles,bq_c=list(fields[6:8]),
                mcu_c=list(fields[8:10]),cell_mv=cells[:6] if valid else cells,
                sum_mv=sum(cells) if valid else None)


def listen(seconds=20):
    # No bind to any UDP port. Do not compete for or divert controller traffic.
    counts = {}
    ipv4 = board = state_ports = 0
    last = {}
    start = time.monotonic()
    with socket.socket(socket.AF_PACKET,socket.SOCK_DGRAM,socket.htons(0x0800)) as rx:
        rx.settimeout(.25)
        while time.monotonic()-start < seconds:
            try:
                ip = rx.recv(1116)
            except socket.timeout:
                continue
            ipv4 += 1
            if ip[12:16] == b'\xc0\xa8\x7b\x0a':
                board += 1
            if len(ip) >= 28 and ip[9] == 17:
                pos = (ip[0] & 15)*4
                if int.from_bytes(ip[pos:pos+2],'big') in (8007,8082):
                    state_ports += 1
            row = observe(ip)
            if row is None:
                continue
            key = row['source']
            counts[key] = counts.get(key,0)+1
            last[key] = (time.monotonic(),row)
    now = time.monotonic()
    recent = {}
    for key,(stamp,row) in last.items():
        if 0 <= now-stamp <= 2:
            recent[key] = dict(row,age_s=round(now-stamp,3))
    return dict(seconds=round(now-start,2),packets=counts,recent=recent,
                ipv4=ipv4,board_ipv4=board,state_port_udp=state_ports,diagnostic_only=True)


if __name__ == '__main__':
    print(json.dumps(listen(),sort_keys=True))
