import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from release import rail
from watchdog import observe
from test_fleet import readings


class PowerWatch(unittest.TestCase):
    def test_voltage_and_telemetry(self):
        with tempfile.TemporaryDirectory() as d,patch.dict('os.environ',XDG_RUNTIME_DIR=d):
            root = Path(d)
            source = root/'hwmon4'
            source.mkdir()
            (source/'name').write_text('rpi_volt')
            alarm = source/'in0_lcrit_alarm'
            snapshot = root/'komatachi-health.json'
            out = root/'komatachi-pack-watch.json'
            def read(now,last,low=False):
                rows = readings(now)
                if low:
                    rows[-1]['battery_pct'] = 23
                snapshot.write_text(json.dumps(dict(history=rows,checked_s=now,failed_hashes=[])))
                state,last = observe(root,root,now,last)
                out.write_text(json.dumps(state))
                return rail(now),last
            self.assertEqual(rail(100),'unknown')
            self.assertEqual(read(100,0),('unknown',100))
            alarm.write_text('1')
            self.assertEqual(read(101,100),('undervoltage',101))
            alarm.write_text('0')
            self.assertEqual(read(130,101),('settling',101))
            self.assertEqual(read(131,101),('normal',101))
            self.assertEqual(rail(135),'stale')
            self.assertEqual(read(140,101,True),('normal/blocked',101))
            inconsistent = json.loads(out.read_text())
            inconsistent['block_updates'] = False
            out.write_text(json.dumps(inconsistent))
            self.assertEqual(rail(140),'normal/blocked')
            snapshot.unlink()
            self.assertTrue(observe(root,root,141,101)[0]['block_updates'])

    def test_persistent_observer_pins(self):
        import hashlib
        base = Path(__file__).resolve().parent
        installer = (base/'persist_watch.sh').read_text()
        names = ('power.py','watchdog.py','komatachi-pack-watch.service')
        for name in names:
            digest = hashlib.sha256((base/name).read_bytes()).hexdigest()
            self.assertIn(digest+'  '+name+'\n',installer)
        service = (base/names[-1]).read_text().splitlines()
        self.assertEqual([s for s in service if s.startswith('Exec')],[
            'ExecStartPre=/usr/bin/sha256sum --quiet -c SHA256SUMS',
            'ExecStart=/usr/bin/python3 -EsB watchdog.py'])
        self.assertIn('WantedBy=default.target',service)
