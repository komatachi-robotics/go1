import json
import os
from pathlib import Path
import tempfile
import unittest

from power import IndependentPack, indicator_range
from shutdown_drill import ALL, NANOS, coordinate, exercise, permitted


class Reader(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)/'pack'
        self.feed = IndependentPack(self.path,'abc','current')

    def sample(self,**changes):
        data = dict(pack_id='abc',boot_id='current',sequence=8,sample_s=10,soc=23,valid=True)
        data.update(changes)
        self.path.write_text(json.dumps(data))
        return self.feed.read(11)

    def test_identity_freshness_and_replay(self):
        self.assertIsNone(self.feed.read(11))
        for bad in (dict(pack_id='other'),dict(boot_id='previous'),dict(valid=False),
                    dict(sample_s=12),dict(sample_s=5),dict(sample_s=float('nan')),
                    dict(sequence=True),dict(soc=False),dict(soc=101),dict(soc=-1)):
            self.assertIsNone(self.sample(**bad))
        self.assertEqual(self.sample(),23)
        self.assertIsNone(self.sample())
        self.assertIsNone(self.sample(sequence=9))
        self.assertIsNone(self.sample(sequence=7,sample_s=11))
        self.assertEqual(self.sample(sequence=9,sample_s=11,soc=0),0)

    def test_untrusted_files(self):
        self.path.write_text('{')
        self.assertIsNone(self.feed.read(11))
        self.path.chmod(0o666)
        self.assertIsNone(self.sample())
        self.path.unlink()
        self.path.symlink_to('missing')
        self.assertIsNone(self.feed.read(11))
        self.path.unlink()
        os.mkfifo(str(self.path))
        self.assertIsNone(self.feed.read(11))

    def test_indicator(self):
        self.assertEqual(indicator_range('1F00'),(25.,37.5))
        self.assertEqual(indicator_range('1111'),(87.5,100.))
        for bad in ('0000','F1F0','0011','1'):
            self.assertIsNone(indicator_range(bad))


class Shutdown(unittest.TestCase):
    def test_interlocks(self):
        rows = [dict(battery_pct=21,bms_feed='independent',uptime_s=t,bms_received_s=t)
                for t in (1,11,21)]
        self.assertTrue(permitted(rows,22,True,True))
        for a,b in [(False,True),(True,False),(1,True)]:
            self.assertFalse(permitted(rows,22,a,b))
        self.assertFalse(permitted(rows,27,True,True))
        for bad in (dict(bms_feed='received'),dict(bms_received_s=None),dict(battery_pct=26),
                    dict(bms_received_s=11),dict(battery_pct=None),dict(uptime_s=30)):
            self.assertFalse(permitted(rows[:-1]+[dict(rows[-1],**bad)],22,True,True))

    def test_invalid_evidence(self):
        rows = [dict(battery_pct=21,bms_feed='independent',uptime_s=t,bms_received_s=t)
                for t in (0,.25,.5)]
        for now in (True,None,float('inf'),float('nan')):
            self.assertFalse(permitted(rows,now,True,True))
        rows[0]['bms_received_s'] = -1
        self.assertFalse(permitted(rows,1,True,True))

    def test_exceptions_and_non_boolean_interlock(self):
        def fail(*args):
            raise OSError('lost connection')
        for gate in (fail,lambda:1):
            self.assertEqual(coordinate(fail,gate),([], 'blocked'))
        self.assertEqual(coordinate(fail,lambda:True),([], 'incomplete'))

    def test_lost_interlock_before_each_phase(self):
        for index in range(3):
            gate = iter([True]*index+[False])
            events,result = coordinate(lambda n,p:(n,p),lambda:next(gate))
            self.assertEqual(result,'blocked')
            self.assertEqual(len(events),[0,4,7][index])

    def test_missing_ack_never_exits_pi(self):
        for node in ALL:
            for stage in ('prepare','exit'):
                def call(n,p):
                    return None if (n,p)==(node,stage) else (n,p)
                events,result = coordinate(call,lambda:True)
                self.assertEqual(result,'incomplete')
                self.assertNotIn(('pi','exit'),events)
                if stage == 'prepare':
                    self.assertFalse(any(p=='exit' for n,p in events))

    def test_four_children(self):
        events,result = exercise()
        self.assertEqual(result,'drill_complete')
        self.assertEqual(events,[(n,'prepare') for n in ALL]+[(n,'exit') for n in NANOS+('pi',)])


if __name__ == '__main__':
    unittest.main()
