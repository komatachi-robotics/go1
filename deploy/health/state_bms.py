"""Bounded passive Go1 battery observation on Linux. No UDP endpoint or commands."""
import json
import socket
import struct
import time


def observe(ip):
    """Decode an IPv4 datagram from an AF_PACKET/SOCK_DGRAM listener."""
    if len(ip) < 31 or ip[0] != 0x45 or ip[9] != 17:
        return None
    if (int.from_bytes(ip[2:4],'big') != len(ip) or
            int.from_bytes(ip[6:8],'big') & 0x3fff or
            int.from_bytes(ip[24:26],'big') != len(ip)-20):
        return None
    source = ip[12:16]
    port = int.from_bytes(ip[20:22],'big')
    payload = ip[28:]
    n = len(payload)
    if (source == bytes([192,168,123,161]) and ip[16:20] == bytes([239,255,76,67])
            and int.from_bytes(ip[22:24],'big') == 7667 and payload[:4] == b'LC02'):
        # SDK LCM::Send publishes the expanded struct without an extra type tag.
        channel,_,payload = payload[8:].partition(b'\0')
        if payload[:2] != b'\xfe\xef':
            return None
        if channel == b'LCM_Low_State' and len(payload)==937 and payload[2]==255:
            kind = 'LCM_Low_State'
        elif channel == b'LCM_High_State' and len(payload)==1087 and payload[2] in (0,0xee):
            kind = 'LCM_High_State'
        else:
            return None
        offset, scale, fmt = 835, 1, '10H'
    elif payload[:2] != b'\xfe\xef':
        return None
    elif source == bytes([192,168,123,10]) and port == 8007 and n in (807,820) and ip[30] == 255:
        offset, scale, fmt, kind = 715, 32, '10B', 'LowState'
    elif source == bytes([192,168,123,161]) and n == 1087 and ip[30] in (0x00,0xee):
        if port == 8082:
            kind = 'HighState'
        elif port == 8010 and ip[16:20] == source and int.from_bytes(ip[22:24],'big') == 8084:
            # appTransit 1.5.0 receives the same HighState via a Pi-local socket.
            kind = 'AppState'
        else:
            return None
        offset, scale, fmt = 835, 1, '10H'
    else:
        return None
    fields = struct.unpack_from('<4BiH4b'+fmt,payload,offset)
    major, minor, status, soc, current, cycles = fields[:6]
    cells = [v*scale for v in fields[10:]]
    if soc > 100:
        return dict(source=kind,error='invalid SOC')
    if not any(fields):
        return dict(source=kind,error='empty BMS')
    # Ten places, six cells. The real pack leaves 2, 3, 7 and 8 empty (32 mV); the simulator the last four.
    used = next((p for p in ((0,1,4,5,6,9),range(6))
                 if all(1500 <= c <= 5000 if i in p else c <= 32 for i,c in enumerate(cells))),None)
    valid = used is not None
    if valid:
        cells = [cells[i] for i in used]
    return dict(source=kind,version=[major,minor],status=status,soc=soc,
                current_ma=current,cycles=cycles,bq_c=list(fields[6:8]),
                mcu_c=list(fields[8:10]),cell_mv=cells,
                sum_mv=sum(cells) if valid else None)


class Usage:
    """Net consumption over contiguous sample intervals. Negative current drains."""
    def __init__(self):
        self.previous = None
        self.seconds = self.wh = self.mah = 0.0
        self.peak = None

    def interrupt(self):
        self.previous = None

    def sample(self, now, mv, ma):
        watts = -mv * ma / 1e6
        self.peak = watts if self.peak is None else max(self.peak, watts)
        if self.previous is not None:
            stamp, power, current = self.previous
            dt = now - stamp
            if 0 < dt <= .75:
                self.seconds += dt
                self.wh += (power + watts) * dt / 7200
                self.mah -= (current + ma) * dt / 7200
        self.previous = now, watts, ma

    def report(self, now):
        fresh = self.previous and 0 <= now - self.previous[0] <= .75
        return dict(power_w=self.previous[1] if fresh else None,
                    peak_w=self.peak, covered_s=self.seconds,
                    mean_w=self.wh * 3600 / self.seconds if self.seconds else None,
                    net_wh=self.wh if self.seconds else None,
                    net_mah=self.mah if self.seconds else None)


class LivePack:
    """Keep forwarded observations separate from tick-checked board feedback."""
    def __init__(self):
        self.last = None
        self.count = 0
        self.forwarded = {}
        self.usage = Usage()
        self.forwarded_usage = {}

    def accept(self, ip, row, now):
        if row is None:
            return
        kind = row['source']
        if kind in ('HighState','AppState','LCM_Low_State','LCM_High_State'):
            # No board tick in HighState. Show only a separate, unverified
            # indication. Repeated payloads do not extend its lifetime.
            meter = self.forwarded_usage.setdefault(kind, Usage())
            if not row.get('sum_mv'):
                meter.interrupt()
                self.forwarded.pop(kind,None)
                return
            history = self.forwarded.setdefault(kind,[])
            # Exclude LCM sequence numbers. A republished frame can look new.
            payload = bytes(ip[28:])
            if kind.startswith('LCM_'):
                payload = payload[9+len(kind):]
            if kind == 'LCM_Low_State' and history:
                tick = struct.unpack_from('<I',payload,885)[0]
                prev = struct.unpack_from('<I',history[-1][1],885)[0]
                delta = (tick-prev) % (1<<32)
                if delta == 0:
                    return
                if delta >= 1<<31:
                    history.clear()
                    meter.interrupt()
            if not any(prev==payload for _,prev,_ in history):
                meter.sample(now, row['sum_mv'], row['current_ma'])
                history.append((now,payload,row))
                del history[:-3]
            return
        if kind!='LowState':
            return
        if not row.get('sum_mv'):
            self.usage.interrupt()
            self.last = None
            self.count = 0
            return
        tick = struct.unpack_from('<I',ip,28+755)[0]
        if self.last:
            previous,stamp,_ = self.last
            delta = (tick-previous) % (1<<32)
            if delta==0:
                return
            if delta>=1<<31 or not 0 <= now-stamp <= .75:
                self.usage.interrupt()
                self.count = 0
        self.last = tick,now,row
        self.count += 1
        self.usage.sample(now, row["sum_mv"], row["current_ma"])

    def display(self,now):
        result = self._charge(now)
        result["usage"] = self.usage.report(now)
        if self.forwarded_usage:
            result["unverified_usage"] = {k: m.report(now) for k,m in self.forwarded_usage.items()}
        return result

    def _charge(self,now):
        if self.count<3 or not 0 <= now-self.last[1] <= .75:
            result = dict(battery_pct=None,source='LowState',diagnostic_only=True)
            for kind,history in self.forwarded.items():
                if (len(history)==3 and 0 <= now-history[0][0] <= .75
                        and len({row['soc'] for _,_,row in history})==1):
                    result.setdefault('unverified_pct',{})[kind] = history[-1][2]['soc']
            return result
        tick,stamp,row = self.last
        return dict(row,battery_pct=row['soc'],tick=tick,age_ms=round((now-stamp)*1000,1),
                    diagnostic_only=True)


def listen(seconds=20,live=False):
    # No bind to any UDP port. Do not compete for or divert controller traffic.
    counts = {}
    ipv4 = board = state_ports = 0
    last = {}
    pack = LivePack()
    start = next_output = time.monotonic()
    with socket.socket(socket.AF_PACKET,socket.SOCK_DGRAM,socket.htons(0x0800)) as rx:
        rx.settimeout(.25)
        while time.monotonic()-start < seconds:
            now = time.monotonic()
            if live and now>=next_output:
                print(json.dumps(pack.display(now)),flush=True)
                next_output = now+.5
            try:
                ip = rx.recv(1152)
            except socket.timeout:
                continue
            ipv4 += 1
            if ip[12:16] == b'\xc0\xa8\x7b\x0a':
                board += 1
            if len(ip) >= 28 and ip[9] == 17:
                pos = (ip[0] & 15)*4
                if int.from_bytes(ip[pos:pos+2],'big') in (8007,8010,8082):
                    state_ports += 1
            row = observe(ip)
            if row is None:
                continue
            pack.accept(ip,row,time.monotonic())
            key = row['source']
            counts[key] = counts.get(key,0)+1
            last[key] = (time.monotonic(),row)
    now = time.monotonic()
    recent = {}
    for key,(stamp,row) in last.items():
        if 0 <= now-stamp <= 2:
            recent[key] = dict(row,age_s=round(now-stamp,3))
    if live:
        return dict(pack.display(now),packets=counts,board_ipv4=board,state_port_udp=state_ports,seconds=round(now-start,2))
    return dict(usage=pack.usage.report(now),seconds=round(now-start,2),packets=counts,recent=recent,
                ipv4=ipv4,board_ipv4=board,state_port_udp=state_ports,diagnostic_only=True)


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--live',action='store_true')
    parser.add_argument('--seconds',type=int,default=20,metavar='SECONDS')
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error('seconds must be positive')
    result = listen(args.seconds,args.live)
    print(json.dumps(result,sort_keys=True))
    if (args.live and result['usage']['power_w'] is None
            and not any(m['power_w'] is not None for m in result.get('unverified_usage',{}).values())):
        raise SystemExit(1)
