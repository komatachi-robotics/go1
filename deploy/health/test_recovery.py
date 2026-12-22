import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import power
import recover
import status


class Recovery(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name).resolve()
        self.base = self.root/recover.BASE
        self.base.mkdir(parents=True)
        self.paths = []
        manifest = ''
        for name in recover.GROUPS['clouds']:
            p = self.root/name
            p.parent.mkdir(parents=True,exist_ok=True)
            p.write_bytes(name.encode())
            self.paths.append(p)
            manifest += recover.digest(p.read_bytes())+'  '+name+'\n'
        (self.base/'health.sha256').write_text(manifest)
        recover.verify(self.root,'clouds',provision=True)

    def test_restore_empty_and_missing(self):
        self.paths[0].write_bytes(b'')
        self.paths[2].unlink()
        self.assertEqual(recover.verify(self.root,'clouds'),2)
        self.assertEqual(recover.verify(self.root,'clouds'),0)
        self.assertEqual(self.paths[2].stat().st_mode & 0o777,0o700)
        for p in self.paths:
            self.assertEqual(p.read_bytes(),str(p.relative_to(self.root)).encode())

    def test_nonempty_and_redirected_never_replaced(self):
        self.paths[0].write_bytes(b'custom')
        with self.assertRaises(ValueError):
            recover.verify(self.root,'clouds')
        self.assertEqual(self.paths[0].read_bytes(),b'custom')
        self.paths[0].unlink()
        self.paths[0].symlink_to(self.paths[1])
        with self.assertRaises(ValueError):
            recover.verify(self.root,'clouds')

    def test_corrupt_backup_blocks_whole_batch(self):
        backup = self.base/('backup-'+recover.digest(self.paths[2].read_bytes()))
        backup.write_bytes(b'bad')
        for p in self.paths:
            p.unlink()
        with self.assertRaises(ValueError):
            recover.verify(self.root,'clouds')
        self.assertFalse(any(p.exists() for p in self.paths))

    def test_explicit_supply(self):
        pack = self.root/'pack'
        pack.mkdir()
        (pack/'type').write_text('Battery')
        (pack/'present').write_text('1')
        (pack/'capacity').write_text('20')
        with patch.dict(os.environ,GO1_PACK_SUPPLY=''):
            self.assertIsNone(power.capacity(self.root))
        with patch.dict(os.environ,GO1_PACK_SUPPLY='pack'):
            self.assertEqual(power.capacity(self.root),20)
            for value in ('101','-1','broken',''):
                (pack/'capacity').write_text(value)
                self.assertIsNone(power.capacity(self.root))

    def test_advisory_only(self):
        def rows(values):
            return [dict(uptime_s=i*10,battery_pct=v,drops=[0,0],errors=[0,0])
                    for i,v in enumerate(values)]
        self.assertEqual(power.advisory(rows([20,20,None])),'unknown')
        self.assertEqual(power.advisory(rows([20,None,20])),'low_unconfirmed')
        self.assertEqual(power.advisory(rows([20,20,80])),'above_threshold')
        data = rows([25,20,0])
        self.assertEqual(power.advisory(data),'low')
        snap = dict(history=data,battery_status='low',checked_s=15,failed_hashes=[])
        self.assertIn('low battery',status.report(snap,21)['issues'])
        self.assertEqual(status.report(snap,51)['battery_status'],'unknown')
        data[-1]['uptime_s'] = 80
        self.assertEqual(power.advisory(data),'low_unconfirmed')


if __name__ == '__main__':
    unittest.main()
