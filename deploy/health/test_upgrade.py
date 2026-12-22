import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import recover
import upgrade_cloud as upgrade


class Upgrade(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()
        self.target = self.root/recover.CLOUD
        self.base = self.root/recover.BASE
        self.base.mkdir(parents=True)
        self.sha = recover.digest(b'old')
        pins = patch.multiple(upgrade, OLD=self.sha, NEW=recover.digest(b'new'))
        pins.start()
        self.addCleanup(pins.stop)
        lines = []
        for name in recover.GROUPS['clouds']:
            path = self.root/name
            path.parent.mkdir(parents=True,exist_ok=True)
            data = b'old' if path==self.target else b'unchanged'
            path.write_bytes(data)
            lines.append(recover.digest(data)+'  '+name+'\n')
        (self.base/'health.sha256').write_text(''.join(lines))
        (self.target.parent/'SHA256SUMS').write_text(self.sha+'  cloud_map\n')

    def test_roundtrip(self):
        for data in (b'new',b'new',b'old'):
            upgrade.switch(self.root,data)
            self.assertEqual(self.target.read_bytes(),data)
            self.assertTrue(os.access(str(self.target),os.X_OK))
            self.assertEqual((self.target.parent/'SHA256SUMS').read_text(),
                             recover.digest(data)+'  cloud_map\n')
            self.assertEqual(recover.verify(self.root,'clouds'),0)

    def test_interruption(self):
        self.target.write_bytes(b'new')
        self.target.chmod(0o700)
        upgrade.switch(self.root,b'new')
        self.assertEqual(recover.verify(self.root,'clouds'),0)

    def test_unrecognized(self):
        self.assertRaises(ValueError,upgrade.switch,self.root,b'bad')
        self.target.write_bytes(b'custom')
        self.assertRaises(ValueError,upgrade.switch,self.root,b'new')
        self.assertEqual(self.target.read_bytes(),b'custom')
