"""User-session Linux health sampler. Local metrics and optional read-only MQTT telemetry."""
import collections
import hashlib
import json
import os
from pathlib import Path
import sys
import time
from power import capacity, advisory, maintenance, BatteryFeed, IndependentPack

HOME = Path.home()
NET = Path('/sys/class/net/eth0/statistics')
RUNTIME = Path(os.environ.get('XDG_RUNTIME_DIR', '/run/user/%d' % os.getuid()))


def read_number(path):
    try:
        return int(path.read_text())
    except (OSError, ValueError):
        return None


def counters():
    with open('/proc/stat') as f:
        cpu = list(map(int, f.readline().split()[1:9]))
    return (time.monotonic(), sum(cpu), cpu[3]+cpu[4],
            [read_number(NET / name) for name in
             ('rx_bytes','tx_bytes','rx_dropped','tx_dropped','rx_errors','tx_errors')])


def rates(old, new):
    elapsed = new[0]-old[0]
    ticks = new[1]-old[1]
    idle = new[2]-old[2]
    busy = round(100*(1-idle/ticks), 1) if 0 <= idle <= ticks and ticks else None
    diff = [b-a if a is not None and b is not None and b >= a else None
            for a,b in zip(old[3],new[3])]
    speed = [round(x/elapsed/1024, 1) if x is not None and elapsed > 0 else None
             for x in diff[:2]]
    return dict(cpu_pct=busy, eth0_KiB_s=speed, drops=diff[2:4], errors=diff[4:])


def integrity(manifest):
    bad = []
    for line in manifest.read_text().splitlines():
        digest, name = line.split(None, 1)
        try:
            if hashlib.sha256((HOME/name).read_bytes()).hexdigest() == digest:
                continue
        except OSError:
            pass
        bad.append(name)
    return bad


def sample(old, new):
    row = rates(old,new)
    with open('/proc/meminfo') as f:
        mem = {s.split(':')[0]: int(s.split()[1]) for s in f}
    disk = os.statvfs(str(HOME))
    temp = read_number(Path('/sys/class/thermal/thermal_zone0/temp'))
    row.update(load1=os.getloadavg()[0],
               available_MiB=mem['MemAvailable']//1024,
               swap_used_MiB=(mem['SwapTotal']-mem['SwapFree'])//1024,
               disk_free_MiB=disk.f_bavail*disk.f_frsize//1048576,
               zone0_C=None if temp is None else temp/1000.,
               battery_pct=capacity())
    if (HOME/'go1/front-v1/camera.env').exists():
        try:
            expiry = float((HOME/'go1/front-v1/clock').read_text().split()[1])
            row['clock_valid'] = 0 < expiry-new[0] <= 71
        except (OSError, ValueError, IndexError):
            row['clock_valid'] = False
    return row


def main():
    current = RUNTIME/'komatachi-health.json'
    pending = current.with_suffix('.tmp')
    history = collections.deque(maxlen=60)
    feed = None
    pack = None
    if 'GO1_READER_PACK_ID' in os.environ:
        pack = IndependentPack(RUNTIME/'go1-pack.json', os.environ['GO1_READER_PACK_ID'],
                               Path('/proc/sys/kernel/random/boot_id').read_text().strip())
    elif (HOME/'go1/front-v1/cloud_maps.py').is_file() and not os.getenv('GO1_PACK_SUPPLY'):
        feed = BatteryFeed()
        try:
            feed.start()
        except (ImportError, OSError, ValueError):
            feed.reset('unavailable')
    previous = None
    old = counters()
    check_at = 0
    while True:
        time.sleep(10 if history else 2)
        new = counters()
        if new[0] >= check_at:
            bad = integrity(Path('health.sha256'))
            check_at = new[0]+300
        row = sample(old,new)
        if pack is not None:
            soc = pack.read(time.monotonic())
            row.update(battery_pct=soc,bms_feed='independent',
                       bms_received_s=pack.last[1] if soc is not None else None)
        elif feed is not None:
            state, soc, count, stamp = feed.read(time.monotonic())
            row.update(battery_pct=soc,bms_feed=state,bms_messages=count,bms_received_s=stamp)
        row['uptime_s'] = time.monotonic()
        history.append(row)
        old = new
        recent = list(history)[-3:]
        gate = maintenance(recent,time.monotonic()) if pack or feed else 'no_reader'
        if gate != previous:
            print('battery maintenance gate',gate,file=sys.stderr,flush=True)
            previous = gate
        pending.write_text(json.dumps(dict(history=list(history), failed_hashes=bad,
                                           battery_status=advisory(recent), maintenance=gate,
                                           checked_s=check_at-300), allow_nan=False))
        os.replace(str(pending),str(current))


if __name__ == '__main__':
    main()
