import os
from pathlib import Path
import tempfile
import struct
import unittest
from types import SimpleNamespace as Record

import numpy as np
import aligned
import terrain
import sync


class Front(unittest.TestCase):
    def test_clock_link_survives_without_old_sample(self):
        cwd = os.getcwd()
        with tempfile.TemporaryDirectory() as folder:
            try:
                os.chdir(folder)
                Path('clock').write_text('old sample')
                path = Path(sync.ram_clock(folder))
                self.assertFalse(Path('clock').exists())
                path.write_text('fresh')
                self.assertEqual(Path('clock').read_text(), 'fresh')
                inode = os.lstat('clock').st_ino
                sync.ram_clock(folder)
                self.assertEqual(inode, os.lstat('clock').st_ino)
                path.unlink()
                self.assertFalse(Path('clock').exists())
            finally:
                os.chdir(cwd)

    def test_boot_slew_and_clock_steps(self):
        previous = 280715968.3
        self.assertFalse(sync.agrees(None, previous))
        self.assertFalse(sync.agrees(previous, previous-.0005*20))
        for i in range(60):
            current = previous-.0005*sync.REFRESH_SECONDS+(-1)**i*.0004
            self.assertTrue(sync.agrees(previous, current))
            previous = current
        self.assertFalse(sync.agrees(previous, previous+.006))

    def test_refresh_cadence(self):
        self.assertEqual(sync.next_delay(None, 1., 10.),2)
        self.assertEqual(sync.next_delay(1., 1.001, 2.),9)
        self.assertEqual(sync.next_delay(1., 1.0045, 9.),9)
        self.assertEqual(sync.next_delay(1., 1.0001, 9.),20)
        self.assertEqual(sync.next_delay(1., 1.012, 20.),2)
        self.assertGreater(sync.BACKOFF_SECONDS,20)

    def test_refresh_failure_removes_valid_offset(self):
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as folder:
            path = str(Path(folder)/'offset')
            observed = []
            def tick(delay):
                observed.append(Path(path).exists())
                if len(observed) == 3:
                    raise RuntimeError('done')
            with patch.object(sync.sys,'argv',['sync.py','--watch']), \
                    patch.dict(os.environ,XDG_RUNTIME_DIR=folder), \
                    patch.object(sync,'ram_clock',return_value=path), \
                    patch.object(sync,'sample',side_effect=[(.001,1.),(.001,1.),OSError('lost')]), \
                    patch.object(sync.time,'sleep',side_effect=tick), \
                    self.assertRaisesRegex(RuntimeError,'done'):
                sync.main()
            self.assertEqual(observed,[False,True,False])

    def test_alignment(self):
        self.assertAlmostEqual(aligned.aligned(110., 10., 50., 100.05), 150.)
        for t, applied, delta in [(111., 10., 50.), (109., 10., 50.), (110., None, 50.),
                                  (110., 10., None), (float("nan"), 10., 50.)]:
            self.assertIsNone(aligned.aligned(t, applied, delta, 100.05))

    def test_utc_decode(self):
        self.assertEqual(sync.unpack(struct.pack('!II', sync.EPOCH+30, 2**31), 0), 30.5)

    def test_freshness_and_geometry(self):
        z = np.zeros((200,232), dtype='<u2')
        z[0,0], z[-1,-1] = 220, 550
        msg = Record(encoding='16UC1', is_bigendian=False, width=232, height=200,
                     step=464, data=z.tobytes(), header=Record(frame_id='komatachi_front_optical',
                                                            stamp=Record(to_sec=lambda: 3.)))
        result = terrain.packet(msg, 3.05)
        self.assertEqual(struct.unpack_from('<I', result)[0], 2)
        np.testing.assert_allclose(np.frombuffer(result[4:], '<f4'),
                                   [.22, .231, .199, .55, -.5775, -.4975], atol=1e-6)
        for t in (2., 3.21):
            self.assertRaises(ValueError, terrain.packet, msg, t)
        for data in (b'', bytes(92800), b'\xff'*92800):
            msg.data = data
            self.assertRaises(ValueError, terrain.packet, msg, 3.05)


if __name__ == '__main__':
    unittest.main()
