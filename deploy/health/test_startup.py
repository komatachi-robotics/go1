from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import startup_audit as audit


class Startup(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()
        self.proc = self.root/'proc'
        self.pid = self.proc/'1'
        self.pid.mkdir(parents=True)
        (self.pid/'comm').write_text('init\n')
        (self.pid/'cmdline').write_bytes(b'/sbin/init\0')
        (self.proc/'net').mkdir()
        for name in ('udp','udp6'):
            (self.proc/'net'/name).write_text('sl local_address rem_address st\n')
        for tree in ('Unitree','bk_Unitree'):
            path = self.root/tree/'autostart'/'.startlist.sh'
            path.parent.mkdir(parents=True)
            path.write_bytes(b'roscore\nconfigNetwork\n07obstacle\n')
        self.backup = path
        baseline = {'.startlist.sh':audit.BASELINE['.startlist.sh']}
        mock = patch.object(audit,'BASELINE',baseline)
        mock.start()
        self.addCleanup(mock.stop)

    def test_backup_drift(self):
        audit.audit_startup(self.root,self.proc)
        self.backup.write_bytes(b'triggerSport\n')
        with self.assertRaises(ValueError):
            audit.audit_startup(self.root,self.proc)
        self.backup.unlink()
        with self.assertRaises(ValueError):
            audit.audit_startup(self.root,self.proc)

    def test_controller(self):
        for cmd in (b'/bin/bash\0/home/pi/sportMode.sh\0',b'/opt/Legged_sport\0'):
            (self.pid/'cmdline').write_bytes(cmd)
            with self.assertRaises(ValueError):
                audit.audit_startup(self.root,self.proc)

    def test_udp(self):
        for row in ('0: 00000000:1F90 00000000:0000 07','1: 00000000:0010 00000000:1F90 01','bad'):
            (self.proc/'net/udp6').write_text('sl local_address rem_address st\n'+row+'\n')
            with self.assertRaises(ValueError):
                audit.audit_startup(self.root,self.proc)
