import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch, Mock

from power import maintenance
import fleet
import release as r


def readings(now):
    return [dict(battery_pct=30,bms_feed='independent',uptime_s=now-i,
                 bms_received_s=now-i,disk_free_MiB=500) for i in (20,10,0)]


class Gate(unittest.TestCase):
    def test_hysteresis(self):
        rows = readings(100)
        self.assertEqual(maintenance(rows,100),'ready')
        self.assertEqual(maintenance(rows,116),'unknown')
        self.assertEqual(maintenance(rows[:2],90),'recovering')
        for pct,expected in [(0,'low'),(25,'low'),(29,'reserve'),(101,'unknown'),
                             (False,'unknown'),(None,'unknown')]:
            rows[-1]['battery_pct'] = pct
            self.assertEqual(maintenance(rows,100),expected)
        for changes in [dict(bms_feed='received'),dict(bms_received_s=90),
                        dict(bms_received_s=101),dict(bms_received_s=float('nan'))]:
            rows = readings(100)
            rows[-1].update(changes)
            self.assertNotEqual(maintenance(rows,100),'ready')
        rows = readings(100)
        rows[0]['battery_pct'] = 25
        self.assertEqual(maintenance(rows,100),'recovering')

    def test_gate_between_boards(self):
        writes = []
        def call(name,action='plan',expected=None):
            if action=='apply':
                writes.append(name)
            return dict(revision='a',changes=['health.py'],gate='unknown' if writes else 'ready',messages=None)
        with self.assertRaises(RuntimeError):
            fleet.rollout(call,'apply')
        self.assertEqual(writes,['nano15'])

    def test_generated_program(self):
        for host in ('pi','nano15'):
            code = fleet.program(host,'plan',None)
            compile(code,'remote','exec')
            self.assertNotIn('from install_file import',code)


class Update(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()
        (self.root/r.BASE).mkdir(parents=True)
        (self.root/r.FRONT).mkdir()
        (self.root/r.FRONT/'cloud_maps.py').touch()
        self.sources = {name:'new = 1' for name in r.COMMON}
        for name in r.COMMON:
            (self.root/name).write_bytes(b'old = 1')
        self.orig = ''.join(r.sha(b'old = 1')+'  '+n+'\n' for n in r.COMMON).encode()
        (self.root/r.MANIFEST).write_bytes(self.orig)
        now = time.monotonic()
        self.snap = dict(history=readings(now),checked_s=now,failed_hashes=[])
        for name,fn in [('rail',Mock(return_value='normal')),('health',Mock(return_value=self.snap)),('restart',Mock())]:
            ctx = patch.object(r,name,fn)
            ctx.start()
            self.addCleanup(ctx.stop)

    def invoke(self,action='apply',expected=None):
        return r.run(self.root,'pi',action,self.sources,expected or r.sha(self.orig))

    def original(self):
        self.assertEqual((self.root/r.MANIFEST).read_bytes(),self.orig)
        for n in r.COMMON:
            self.assertEqual((self.root/n).read_text(),'old = 1')
        self.assertFalse((self.root/r.JOURNAL).exists())

    def test_upgrade_and_rollback(self):
        new = self.invoke()
        self.assertEqual(self.invoke('plan')['changes'],[])
        self.invoke('rollback',new['revision'])
        self.original()

    def test_bad_release(self):
        self.snap['history'][-1]['battery_pct'] = 24
        with self.assertRaises(ValueError):
            self.invoke()
        self.original()
        r.restart.assert_not_called()

    def test_restart_failure(self):
        r.restart.side_effect = [RuntimeError(),None]
        with self.assertRaises(RuntimeError):
            self.invoke()
        self.original()

    def test_interrupted_repair(self):
        r.restart.side_effect = [RuntimeError(),RuntimeError()]
        with self.assertRaises(RuntimeError):
            self.invoke()
        self.assertTrue((self.root/r.JOURNAL).exists())
        with self.assertRaises(ValueError):
            self.invoke('plan')
        r.restart.side_effect = None
        self.invoke('recover')
        self.original()

    def test_partial_write(self):
        original = r.write
        def fail(root,name,data):
            if name==r.COMMON[1] and data==b'new = 1':
                raise OSError('disk error')
            original(root,name,data)
        with patch.object(r,'write',fail),self.assertRaises(OSError):
            self.invoke()
        self.original()

    def test_local_edit(self):
        path = self.root/r.COMMON[0]
        path.write_text('local')
        with self.assertRaises(ValueError):
            self.invoke()
        self.assertEqual(path.read_text(),'local')
        r.restart.assert_not_called()

    def test_nano_clock_and_rollback(self):
        (self.root/r.FRONT/'cloud_maps.py').unlink()
        for name in r.CAMERA:
            (self.root/name).write_bytes(b'old = 1')
            self.sources[name] = 'new = 2'
        self.orig += ''.join(r.sha(b'old = 1')+'  '+n+'\n' for n in r.CAMERA).encode()
        (self.root/r.MANIFEST).write_bytes(self.orig)
        self.snap['history'][-1]['clock_valid'] = True
        clock = self.root/r.FRONT/'clock'
        for data in ('nan '+str(time.monotonic()+60),'1 0','garbage'):
            clock.write_text(data)
            with self.assertRaises(ValueError):
                r.run(self.root,'nano13','apply',self.sources,r.sha(self.orig))
            self.original()
        clock.write_text('1 '+str(time.monotonic()+60))
        new = r.run(self.root,'nano13','apply',self.sources,r.sha(self.orig))
        r.run(self.root,'nano13','rollback',self.sources,new['revision'])
        self.original()
        for name in r.CAMERA:
            self.assertEqual((self.root/name).read_bytes(),b'old = 1')

    def test_corrupt_backup_preserves_installation(self):
        (self.root/r.BASE/('backup-'+r.sha(b'old = 1'))).write_bytes(b'corrupt')
        with self.assertRaises(ValueError):
            self.invoke()
        self.original()
        r.restart.assert_not_called()
