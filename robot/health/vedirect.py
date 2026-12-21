"""Receive VE.Direct TEXT from a dedicated external battery monitor on Linux."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import re
import select
import tempfile
import termios
import time

START = b'\r\nPID\t'
END = b'\r\nChecksum\t'
PRODUCTS = {0x203,0x204,0xA381,0xA383,0xA389,0xA38A,0xA38B}


def decode(frame, product):
    if (len(frame)>1024 or not frame.startswith(START)
            or not frame[:-1].endswith(END) or sum(frame)%256):
        return None
    fields = {}
    for line in frame[2:-len(END)-1].split(b'\r\n'):
        parts = line.split(b'\t')
        if len(parts)!=2 or parts[0] in fields or not re.fullmatch(b'[ -~]+',parts[1]):
            return None
        fields[parts[0]] = parts[1]
    try:
        if product not in PRODUCTS or int(fields[b'PID'],16)!=product:
            return None
        soc,volts,amps = (fields[k] for k in (b'SOC',b'V',b'I'))
        if not (soc.isdigit() and volts.isdigit() and re.fullmatch(b'-?[0-9]+',amps)):
            return None
        if not (0 <= int(soc) <= 1000 and 0 < int(volts) <= 65535 and abs(int(amps))<=2000000):
            return None
        if fields[b'Alarm'] not in (b'ON',b'OFF') or not fields[b'AR'].isdigit():
            return None
        alarm = fields[b'Alarm']==b'ON' or int(fields[b'AR'])!=0
        return dict(soc=int(soc)//10,voltage_mv=int(volts),current_ma=int(amps),
                    alarm=alarm,valid=not alarm)
    except (KeyError,ValueError):
        return None


class Parser:
    def __init__(self,product):
        self.product = product
        self.buf = b''

    def feed(self,data):
        self.buf += data
        out = []
        while True:
            pos = self.buf.find(END)
            if pos<0 or pos+len(END)>=len(self.buf):
                if len(self.buf)>1024:
                    self.buf = self.buf[-len(START):]
                    out.append(None)
                return out
            end = pos+len(END)+1
            block,self.buf = self.buf[:end],self.buf[end:]
            # History-only blocks have no live SOC. Never renew a reading from one.
            if block.startswith(b'\r\nH1\t') and not sum(block)%256:
                continue
            out.append(decode(block,self.product))


def publish(path,identity,record,now):
    row = dict(identity,sample_s=now,sequence=int(now*1000000),valid=False)
    if record:
        row.update(record)
    fd,tmp = tempfile.mkstemp(dir=str(path.parent))
    try:
        with os.fdopen(fd,'w') as f:
            json.dump(row,f,allow_nan=False)
        os.replace(tmp,str(path))
    finally:
        if os.path.exists(tmp):
            os.unlink(tmp)


def configure(fd):
    fcntl.flock(fd,fcntl.LOCK_EX | fcntl.LOCK_NB)
    attrs = termios.tcgetattr(fd)
    attrs[:6] = [0,0,termios.CS8 | termios.CLOCAL | termios.CREAD,0,
                 termios.B19200,termios.B19200]
    attrs[6][termios.VMIN] = 1
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd,termios.TCSAFLUSH,attrs)


def receive(fd,product,path,identity):
    parser = Parser(product)
    last = time.monotonic()
    good = 0
    while True:
        ready,_,_ = select.select([fd],[],[],1)
        now = time.monotonic()
        if now-last>3:
            good = 0
            parser = Parser(product)
            termios.tcflush(fd,termios.TCIFLUSH)
            publish(path,identity,None,now)
            last = now
            continue
        if not ready:
            continue
        data = os.read(fd,4096)
        if not data:
            raise EOFError('monitor disconnected')
        records = parser.feed(data)
        if not records:
            continue
        record = records[0] if len(records)==1 and now-last>=.4 else None
        good = good+1 if record and record['valid'] else 0
        publish(path,identity,record if good>=2 or not good else None,now)
        last = now


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('device',type=Path)
    parser.add_argument('product',type=lambda x:int(x,0),choices=PRODUCTS)
    parser.add_argument('pack_id')
    a = parser.parse_args()
    if (a.device.parent!=Path('/dev/serial/by-id') or not a.device.is_symlink()
            or not re.fullmatch('/dev/tty(USB|ACM)[0-9]+',str(a.device.resolve()))
            or not re.fullmatch('[A-Za-z0-9_.-]{1,64}',a.pack_id)):
        parser.error('expected a dedicated USB serial monitor by ID and a pack identifier')
    runtime = Path(os.environ['XDG_RUNTIME_DIR'])
    identity = dict(pack_id=a.pack_id,boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip())
    path = runtime/'go1-pack.json'
    with (runtime/'go1-pack.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX | fcntl.LOCK_NB)
        fd = os.open(str(a.device),os.O_RDONLY | os.O_NONBLOCK | os.O_NOCTTY)
        try:
            configure(fd)
            publish(path,identity,None,time.monotonic())
            receive(fd,a.product,path,identity)
        finally:
            os.close(fd)
            publish(path,identity,None,time.monotonic())


if __name__=='__main__':
    main()
