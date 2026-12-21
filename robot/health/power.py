"""Advisory only. Never invoke shutdown or contact the robot controller."""
import os
from pathlib import Path


def capacity(root=Path('/sys/class/power_supply')):
    # Only use a specifically configured, independently verified battery.
    name = os.environ.get('GO1_PACK_SUPPLY','')
    if not name or Path(name).name != name or name in ('.','..'):
        return None
    pack = root/name
    try:
        if (pack/'type').read_text().strip() != 'Battery':
            return None
        if (pack/'present').read_text().strip() != '1':
            return None
        value = int((pack/'capacity').read_text())
        return value if 0 <= value <= 100 else None
    except (OSError,ValueError):
        return None


def advisory(rows, threshold=25):
    # Three consecutive fresh samples. No inference from elapsed time,
    # regulator voltage, missing reports or auxiliary batteries.
    last = rows[-1]['battery_pct']
    if last is None:
        return 'unknown'
    if last > threshold:
        return 'above_threshold'
    recent = rows[-3:]
    if (len(recent) == 3 and
            all(r['battery_pct'] is not None and r['battery_pct'] <= threshold for r in recent) and
            all(0 < b['uptime_s']-a['uptime_s'] <= 15 for a,b in zip(recent,recent[1:]))):
        return 'low'
    return 'low_unconfirmed'
