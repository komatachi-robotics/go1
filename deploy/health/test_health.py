import hashlib
import subprocess
import sys
import status
from pathlib import Path
import tempfile
import unittest
from unittest import mock
import health
import install_file


class Health(unittest.TestCase):
    def test_rates_and_reset(self):
        old = (0,100,30,[10,20,1,1,1,1])
        new = (2,200,80,[2058,1044,1,0,1,3])
        self.assertEqual(health.rates(old,new),
                         dict(cpu_pct=50., eth0_KiB_s=[1.,.5],drops=[0,None], errors=[0,2]))
        self.assertIsNone(health.rates(old,old)['cpu_pct'])

    def test_stale_and_unhealthy(self):
        snapshot = dict(history=[dict(uptime_s=500, drops=[0,0], errors=[0,0])],
                        checked_s=300,failed_hashes=[])
        self.assertFalse(status.report(snapshot,510)['issues'])
        self.assertIn('stale snapshot',status.report(snapshot,530)['issues'])
        snapshot['failed_hashes'] = ['worker']
        self.assertIn('file mismatch',status.report(snapshot,510)['issues'])

    def test_process_loss_before_rename(self):
        with tempfile.TemporaryDirectory() as d:
            target = Path(d)/'worker'
            target.write_bytes(b'previous')
            code = """
import install_file, os, sys, hashlib
from pathlib import Path
def interrupted(*args):
    os._exit(55)
install_file.os.replace = interrupted
install_file.install(Path(sys.argv[1]), b'next', hashlib.sha256(b'next').hexdigest())
"""
            proc = subprocess.run([sys.executable,'-B','-c',code,str(target)],
                                  cwd=Path(__file__).resolve().parent)
            self.assertEqual(proc.returncode,55)
            self.assertEqual(target.read_bytes(),b'previous')
            install_file.install(target,b'next',hashlib.sha256(b'next').hexdigest())
            self.assertEqual(target.read_bytes(),b'next')

    def test_interruption_and_corruption(self):
        with tempfile.TemporaryDirectory() as d:
            folder = Path(d)
            path = folder/'worker'
            path.write_bytes(b'old')
            data = b'new content'
            digest = hashlib.sha256(data).hexdigest()
            with self.assertRaises(ValueError):
                install_file.install(path, data[:3], digest)
            self.assertEqual(path.read_bytes(),b'old')
            with mock.patch('install_file.os.replace',side_effect=OSError('power interruption')):
                with self.assertRaises(OSError):
                    install_file.install(path,data,digest)
            self.assertEqual(path.read_bytes(),b'old')
            self.assertEqual(list(folder.iterdir()),[path])
            install_file.install(path,data,digest)
            self.assertEqual(path.read_bytes(),data)
            manifest = folder/'health.sha256'
            manifest.write_text(digest+'  worker\n')
            with mock.patch.object(health,'HOME',folder):
                self.assertEqual(health.integrity(manifest),[])
                path.write_bytes(b'')
                self.assertEqual(health.integrity(manifest),['worker'])
                path.unlink()
                self.assertEqual(health.integrity(manifest),['worker'])


if __name__ == '__main__':
    unittest.main()
