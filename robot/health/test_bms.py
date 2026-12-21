import struct
from types import SimpleNamespace
import unittest
from power import BatteryFeed
from status import report


def message(soc,retain=False,dup=False):
    data = struct.pack('<4BiH4b10H',1,2,0,soc,-800,13,22,22,21,21,*([3600]*6+[0]*4))
    return SimpleNamespace(topic='bms/state',payload=data,retain=retain,dup=dup)


class BMS(unittest.TestCase):
    def test_expiry_and_disconnect(self):
        feed = BatteryFeed()
        for pct in (0,25,100):
            feed.message(message(pct),100)
            self.assertEqual(feed.read(101)[1],pct)
        self.assertIsNone(feed.read(99)[1])
        self.assertIsNone(feed.read(106)[1])
        feed.reset('disconnected')
        self.assertIsNone(feed.read(101)[1])

    def test_invalid_or_cached(self):
        feed = BatteryFeed()
        empty = message(0)
        empty.payload = bytes(34)
        short = message(40)
        short.payload = short.payload[:-1]
        for msg in [message(50,retain=True),message(55,dup=True),message(255),short,empty]:
            feed.message(msg,100)
            self.assertIsNone(feed.read(101)[1])

    def test_display_expiry(self):
        row = dict(uptime_s=102,bms_feed='received',bms_received_s=100,
                   battery_pct=33,drops=[0,0],errors=[0,0])
        snap = dict(history=[row],checked_s=100,failed_hashes=[],battery_status='above_threshold')
        self.assertEqual(report(snap,103)['sample']['battery_pct'],33)
        self.assertIsNone(report(snap,116)['sample']['battery_pct'])
        self.assertIn('no fresh battery telemetry',report(snap,116)['issues'])
