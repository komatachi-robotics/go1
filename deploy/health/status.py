"""Read the current user's health snapshot locally on a Go1 computer."""
import json
import os
from pathlib import Path
import sys
import time


def report(snapshot, now):
    row = snapshot['history'][-1].copy()
    age = now-row['uptime_s']
    faults = []
    if not 0 <= age < 25:
        faults.append('stale snapshot')
    if not 0 <= now-snapshot['checked_s'] < 330:
        faults.append('stale integrity check')
    if snapshot['failed_hashes']:
        faults.append('file mismatch')
    if row.get('clock_valid') is False:
        faults.append('expired clock')
    for key in ('drops','errors'):
        if any(value is None or value > 0 for value in row[key]):
            faults.append('eth0 '+key+' or unknown')
    battery = snapshot.get('battery_status','unknown') if 0 <= age < 25 else 'unknown'
    if 'bms_feed' in row:
        stamp = row['bms_received_s']
        if stamp is None or not 0 <= now-stamp <= 15:
            battery = 'unknown'
            faults.append('no fresh battery telemetry')
    if battery == 'unknown':
        row['battery_pct'] = None
    if battery.startswith('low'):
        faults.append('low battery')
    gate = snapshot.get('maintenance','unknown')
    if battery == 'unknown' and gate != 'no_reader':
        gate = 'unknown'
    return dict(maintenance=gate,sample=row, age_s=round(age,1), issues=faults, battery_status=battery,
                failed_hashes=snapshot['failed_hashes'])


if __name__ == '__main__':
    data = (Path(os.environ['XDG_RUNTIME_DIR'])/'komatachi-health.json').read_text()
    result = report(json.loads(data), time.monotonic())
    print(json.dumps(result, sort_keys=True))
    sys.exit(1 if result['issues'] else 0)
