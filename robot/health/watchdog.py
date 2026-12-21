"""Read-only Pi power observer. One private status file in the user's runtime directory."""
import json
import os
from pathlib import Path
import time

from power import maintenance


def voltage(hwmon):
    try:
        paths = [p for p in hwmon.glob('hwmon*') if (p/'name').read_text().strip()=='rpi_volt']
        if len(paths)==1:
            return {'0':'normal','1':'undervoltage'}.get(
                (paths[0]/'in0_lcrit_alarm').read_text().strip(),'unknown')
    except OSError:
        pass
    return 'unknown'


def observe(runtime, hwmon, now, last_fault):
    supply = voltage(hwmon)
    if supply!='normal':
        last_fault = now
    try:
        snap = json.loads((runtime/'komatachi-health.json').read_text())
        rows = snap['history']
        gate = maintenance(rows,now)
        if (snap['failed_hashes'] or not 0 <= now-snap['checked_s'] < 330
                or not 0 <= now-rows[-1]['uptime_s'] <= 15):
            gate = 'unknown'
    except (OSError,ValueError,TypeError,KeyError,AttributeError,IndexError,OverflowError):
        gate = 'unknown'
    stable = supply=='normal' and now-last_fault>=30
    return dict(sample_s=now,supply=supply,stable=stable,battery=gate,
                block_updates=not stable or gate!='ready'),last_fault


def main():
    os.umask(0o077)
    runtime = Path(os.environ['XDG_RUNTIME_DIR'])
    path = runtime/'komatachi-pack-watch.json'
    pending = path.with_suffix('.%d.tmp'%os.getpid())
    last_fault = time.monotonic()
    previous = None
    while True:
        state,last_fault = observe(runtime,Path('/sys/class/hwmon'),time.monotonic(),last_fault)
        with pending.open('x') as out:
            json.dump(state,out,allow_nan=False)
        pending.replace(path)
        key = state['supply'],state['battery'],state['block_updates']
        if key!=previous:
            print('Pi supply %s, pack %s, updates blocked %s'%key,flush=True)
            previous = key
        time.sleep(1)


if __name__=='__main__':
    main()
