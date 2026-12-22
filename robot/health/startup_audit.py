"""Read-only Pi drift checks. Matching this baseline never authorizes motion."""
from pathlib import Path
import hashlib

BASELINE = {
    '.startlist.sh': '04316a4d55ee61cf1f883ae99f0b5dcb480101bc3359b9e664ab6d3703519c76',
    'update.sh': 'c86005f1ef67cfcbf34fcd4c5b9c2d6b445b0d2abc3985d549cddcf01c70e5f4',
    '07obstacle/07obstacle.sh': 'f9081ee738570727714613e65c4efbf91895d5421eeda963ac2f52d5521e1acd',
    '07obstacle/start.sh': 'cf249f8b676a75bfd3202212f36933c40bfba2c4f47744b4daed0f6b2860559d',
    'configNetwork/configNetwork.sh': '407e1c0ad1712de6c404c773088fc381839979d689e5a210b32d305a1fc6666d',
    'roscore/roscore.sh': '75865cd323a6c41fdd2ca5b36e26d1e226dda7aab7fc2ebf94406b434645257d',
    '07obstacle/src/module_data/pointcloud/launch/data_processing.launch':
        '2b360d6ede91fae5f86823172ff9c5a3b4c9dc5a143aa85a4b4dc9b2299b979c',
}
CONTROLLERS = set('Legged_sport triggerSport appTransit go1-core go1-policy go1-low go1d '
                  'keep_sport_alive.sh sportMode.sh triggerSport.sh utrack.sh'.split())
CONTROL_PORTS = {8007,8010,8080,8082,8083,8084,8091,8093}


def audit_startup(root, proc=Path('/proc')):
    for tree in ('Unitree','bk_Unitree'):
        for name,digest in BASELINE.items():
            path = root/tree/'autostart'/name
            if (path.resolve()!=path or not path.is_file()
                    or hashlib.sha256(path.read_bytes()).hexdigest()!=digest):
                raise ValueError('startup drift '+tree+'/'+name)
    if not (proc/'1').is_dir():
        raise ValueError('process list unavailable')
    for pid in proc.iterdir():
        if not pid.name.isdigit():
            continue
        try:
            comm = (pid/'comm').read_bytes().strip()
            args = (pid/'cmdline').read_bytes().split(b'\0')
        except (FileNotFoundError,ProcessLookupError):
            if pid.exists():
                raise
            continue
        if any(arg.rsplit(b'/',1)[-1].decode(errors='replace') in CONTROLLERS
               for arg in [comm]+args):
            raise ValueError('controller process detected, PID '+pid.name)
    for name in ('udp','udp6'):
        lines = (proc/'net'/name).read_text().splitlines()
        if not lines or 'local_address' not in lines[0]:
            raise ValueError('missing UDP header')
        for line in lines[1:]:
            fields = line.split()
            if len(fields)<4:
                raise ValueError('invalid UDP row')
            for addr in fields[1:3]:
                port = int(addr.split(':')[-1],16)
                if port in CONTROL_PORTS:
                    raise ValueError('controller UDP port '+str(port))
