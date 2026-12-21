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


def decode_bms(data):
    """Go1 SDK BmsState, as read by Unitree's web monitor."""
    import struct
    if len(data) != 34:
        return None
    soc = data[3]
    cells = struct.unpack_from('<10H', data, 14)
    # Reject uninitialized and inconsistent six-cell reports. Plausibility
    # checks are for display only. MQTT cannot establish physical safety.
    if soc > 100 or any(cells[6:]) or not all(1500 <= v <= 5000 for v in cells[:6]):
        return None
    return soc


class BatteryFeed:
    """Local MQTT subscriber. No commands, publishing or persistent session."""
    def __init__(self):
        import threading
        self.lock = threading.Lock()
        self.state = 'disconnected'
        self.last = None
        self.received = 0

    def reset(self, state):
        with self.lock:
            self.state = state
            self.last = None

    def message(self, msg, now):
        if msg.topic != 'bms/state':
            return
        with self.lock:
            self.received += 1
            if msg.retain or msg.dup:
                return
            soc = decode_bms(msg.payload)
            self.state = 'invalid' if soc is None else 'received'
            self.last = None if soc is None else (now,soc)

    def read(self, now):
        with self.lock:
            if self.last is None:
                return self.state, None, self.received, None
            stamp, soc = self.last
            if not 0 <= now-stamp <= 5:
                return 'expired', None, self.received, None
            return 'received', soc, self.received, stamp

    def start(self):
        import time
        import paho.mqtt.client as mqtt
        client = mqtt.Client(clean_session=True)

        def connected(c, userdata, flags, rc):
            self.reset('connecting' if rc == 0 else 'refused')
            if rc == 0:
                c.subscribe('bms/state', qos=0)

        client.on_connect = connected
        client.on_subscribe = lambda c,u,i,q: self.reset('waiting' if tuple(q)==(0,) else 'refused')
        client.on_disconnect = lambda c,u,rc: self.reset('disconnected')
        client.on_message = lambda c,u,m: self.message(m,time.monotonic())
        client.reconnect_delay_set(min_delay=2,max_delay=30)
        client.connect_async('127.0.0.1',1883,keepalive=30)
        client.loop_start()
        self.client = client
