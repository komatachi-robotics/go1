"""Synthetic receive-path test in a disposable Linux network namespace only."""
import contextlib
import io
import json
import os,sys
import socket
import struct
import subprocess
import threading
import time

from state_bms import listen
from test_state_bms import packet


def exercise():
    if (len(sys.argv)!=2 or not sys.argv[1].startswith('net:[') or os.readlink('/proc/self/ns/net')==sys.argv[1]
            or {name for _,name in socket.if_nameindex()}!={'lo'}):
        raise RuntimeError('requires an isolated network namespace containing only loopback')
    subprocess.check_call(['ip','link','set','lo','up'])
    subprocess.check_call(['ip','addr','add','192.168.123.10/32','dev','lo'])
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sender:
        sender.setsockopt(socket.SOL_SOCKET,socket.SO_BINDTODEVICE,b'lo\0')
        sender.bind(('192.168.123.10',8007))

        def feedback():
            data = packet(soc=23)
            for i in range(25):
                time.sleep(.05)
                struct.pack_into('<I',data,28+755,2000*i)
                sender.sendto(data[28:],('127.0.0.1',40001))

        out = io.StringIO()
        worker = threading.Thread(target=feedback)
        with contextlib.redirect_stdout(out):
            worker.start()
            final = listen(3,live=True)
            worker.join()
        updates = [json.loads(line)['battery_pct'] for line in out.getvalue().splitlines()]
        if 23 not in updates or updates[-1] is not None or final['battery_pct'] is not None:
            raise RuntimeError('failed simulated battery transition')
        print(json.dumps(dict(simulated=True,display=updates,packets=final['packets'])))


if __name__=='__main__':
    exercise()
