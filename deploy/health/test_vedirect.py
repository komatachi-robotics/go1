import os
import pty
import select
import tempfile
import unittest
from pathlib import Path

from power import IndependentPack
from vedirect import Parser,configure,decode,publish


def frame(soc=b'237',extra=b'',alarm=b'OFF'):
    data = (b'\r\nPID\t0xA389\r\nV\t23740\r\nI\t-1200\r\nSOC\t'+soc+
            b'\r\nAlarm\t'+alarm+b'\r\nAR\t0'+extra+b'\r\nChecksum\t')
    return data+bytes([-sum(data)%256])


class Monitor(unittest.TestCase):
    def test_bad_frames(self):
        for data in (frame(b'---'),frame(b'-1'),frame(b'1001'),frame(extra=b'\r\nSOC\t400'),
                     frame()[:-1]+b'A',frame(alarm=b'bad'),frame()[1:]):
            self.assertIsNone(decode(data,0xA389))
        self.assertIsNone(decode(frame(),0x203))
        self.assertFalse(decode(frame(alarm=b'ON'),0xA389)['valid'])

    def test_chunking(self):
        for i in range(len(frame())+1):
            p = Parser(0xA389)
            rows = p.feed(frame()[:i])+p.feed(frame()[i:]+frame(b'1000'))
            self.assertEqual([r['soc'] for r in rows],[23,100])
        self.assertEqual(Parser(0xA389).feed(b'x'*1025),[None])

    def test_serial_to_consumer(self):
        master,slave = pty.openpty()
        self.addCleanup(os.close,master)
        self.addCleanup(os.close,slave)
        configure(slave)
        os.write(master,frame())
        self.assertTrue(select.select([slave],[],[],1)[0])
        row = Parser(0xA389).feed(os.read(slave,1024))[0]
        self.assertEqual(row['current_ma'],-1200)
        self.assertFalse(select.select([master],[],[],.05)[0])
        with tempfile.TemporaryDirectory() as d:
            path = Path(d)/'go1-pack.json'
            pack = IndependentPack(path,'fixture','boot')
            publish(path,dict(pack_id='fixture',boot_id='boot'),row,10)
            self.assertEqual(pack.read(11),23)
            self.assertIsNone(pack.read(12))
            self.assertIsNone(IndependentPack(path,'fixture','boot').read(16))

    def test_running_reader_and_timeout(self):
        import json
        import multiprocessing
        import time
        from vedirect import receive
        if 'fork' not in multiprocessing.get_all_start_methods():
            self.skipTest('Linux serial test needs fork')
        master,slave = pty.openpty()
        self.addCleanup(os.close,master)
        self.addCleanup(os.close,slave)
        configure(slave)
        with tempfile.TemporaryDirectory() as d:
            path = Path(d)/'go1-pack.json'
            proc = multiprocessing.get_context('fork').Process(target=receive,
                args=(slave,0xA389,path,dict(pack_id='fixture',boot_id='boot')))
            proc.start()
            try:
                for _ in range(3):
                    time.sleep(.6)
                    os.write(master,frame())
                time.sleep(.2)
                self.assertEqual(IndependentPack(path,'fixture','boot').read(time.monotonic()),23)
                time.sleep(3.2)
                self.assertFalse(json.loads(path.read_text())['valid'])
                self.assertTrue(proc.is_alive())
                self.assertFalse(select.select([master],[],[],.05)[0])
            finally:
                proc.terminate()
                proc.join(3)
