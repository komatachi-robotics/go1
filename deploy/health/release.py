"""Remote portion of fleet.py. Only existing diagnostic Python files are writable."""
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import time

from install_file import install
from power import maintenance
from startup_audit import audit_startup

BASE = 'go1/health-v1/'
FRONT = 'go1/front-v1/'
MANIFEST = BASE+'health.sha256'
JOURNAL = BASE+'pending.json'
LAST = BASE+'previous.json'
COMMON = (BASE+'health.py', BASE+'power.py', BASE+'status.py')
CAMERA = (FRONT+'sync.py', FRONT+'aligned.py')


def sha(data):
    return hashlib.sha256(data).hexdigest()


def regular(root, name):
    path = root/name
    if path.resolve() != path or not path.is_file() or root not in path.parents:
        raise ValueError('invalid path '+name)
    return path.read_bytes()


def write(root, name, data):
    path = root/name
    if path.resolve() != path or root not in path.parents:
        raise ValueError('redirected path '+name)
    install(path,data,sha(data))


def manifest(data):
    result = {}
    for line in data.decode().splitlines():
        digest,name = line.split('  ')
        if name in result or len(digest)!=64 or any(c not in '0123456789abcdef' for c in digest):
            raise ValueError('bad manifest')
        result[name] = digest
    return result


def cache(root, data):
    name = BASE+'backup-'+sha(data)
    if not (root/name).exists():
        write(root,name,data)
    if regular(root,name) != data:
        raise ValueError('corrupt backup')


def load(root, key):
    if len(key)!=64 or any(c not in '0123456789abcdef' for c in key):
        raise ValueError('invalid backup key')
    data = regular(root,BASE+'backup-'+key)
    if sha(data)!=key:
        raise ValueError('corrupt backup')
    return data


def health():
    path = Path(os.environ['XDG_RUNTIME_DIR'])/'komatachi-health.json'
    return json.loads(path.read_text())


def rail(now):
    try:
        path = Path(os.environ['XDG_RUNTIME_DIR'])/'komatachi-pack-watch.json'
        data = json.loads(path.read_text())
        if type(data['sample_s']) not in (int,float) or data['sample_s'] < 0:
            return 'unknown'
        if not 0 <= now-data['sample_s'] <= 3:
            return 'stale'
        if data['supply']=='undervoltage':
            return 'undervoltage'
        if data['supply']=='normal':
            if data['stable'] is not True:
                return 'settling'
            if data['block_updates'] is False and data['battery']=='ready':
                return 'normal'
            return 'normal/blocked'
    except (OSError,ValueError,TypeError,KeyError,OverflowError):
        pass
    return 'unknown'


def restart(names):
    units = ['komatachi-health.service']
    if any(n in CAMERA for n in names):
        units += ['komatachi-clock.service','komatachi-aligned.service']
    start = time.monotonic()
    subprocess.check_call(['systemctl','--user','restart']+units,timeout=20)
    for _ in range(30):
        time.sleep(1)
        try:
            snap = health()
            row = snap['history'][-1]
            if (snap['checked_s'] >= start and not snap['failed_hashes']
                    and row['uptime_s'] >= start and row.get('clock_valid',True)):
                for unit in units:
                    subprocess.check_call(['systemctl','--user','is-active','--quiet',unit],timeout=4)
                return
        except (OSError,ValueError,KeyError,IndexError):
            pass
    raise RuntimeError('missing healthy post-restart sample')


def switch(root, allowed, before, after):
    old,new = manifest(before),manifest(after)
    names = [n for n in old if old[n]!=new.get(n)]
    if set(old)!=set(new) or not names or not set(names)<=set(allowed):
        raise ValueError('unexpected release scope')
    if regular(root,MANIFEST) not in (before,after):
        raise ValueError('unknown manifest')
    # Check every file and both recovery sets before modifying any source.
    for name in old:
        if sha(regular(root,name)) not in (old[name],new[name]):
            raise ValueError('local changes '+name)
    payload = {}
    for name in names:
        load(root,old[name])
        payload[name] = load(root,new[name])
        compile(payload[name],name,'exec')
    for name,data in payload.items():
        write(root,name,data)
    write(root,MANIFEST,after)
    restart(names)


def transition(root, allowed, before, after):
    cache(root,before)
    cache(root,after)
    pair = json.dumps([sha(before),sha(after)]).encode()
    write(root,JOURNAL,pair)
    try:
        switch(root,allowed,before,after)
        write(root,LAST,pair)
    except BaseException:
        switch(root,allowed,after,before)
        (root/JOURNAL).unlink()
        raise
    (root/JOURNAL).unlink()


def run(root, role, action, sources, expected):
    pi = role=='pi'
    if (root/(FRONT+'cloud_maps.py')).is_file()!=pi:
        raise ValueError('wrong board role')
    allowed = COMMON if pi else COMMON+CAMERA
    if set(sources)!=set(allowed):
        raise ValueError('wrong file list')
    pending = (root/JOURNAL).exists()
    if action=='recover':
        if not pending:
            raise ValueError('no pending transaction')
        a,b = json.loads(regular(root,JOURNAL))
        switch(root,allowed,load(root,b),load(root,a))
        (root/JOURNAL).unlink()
        return dict(recovered=True)
    if pending:
        raise ValueError('pending transaction, use recover on this board')
    before = regular(root,MANIFEST)
    sums = manifest(before)
    for name,digest in sums.items():
        if sha(regular(root,name))!=digest:
            raise ValueError('file mismatch '+name)
    values = {n:s.encode() for n,s in sources.items()}
    for n,data in values.items():
        compile(data,n,'exec')
    changes = [n for n in allowed if sha(values[n])!=sums[n]]
    snap = health()
    now = time.monotonic()
    row = snap['history'][-1]
    if (not 0 <= now-row['uptime_s'] < 25 or not 0 <= now-snap['checked_s'] < 330
            or snap['failed_hashes'] or row['disk_free_MiB'] < 32):
        raise ValueError('stale or unhealthy diagnostic host')
    if not pi:
        delta,expiry = map(float,(root/FRONT/'clock').read_text().split())
        if (row.get('clock_valid') is not True or not math.isfinite(delta)
                or not 0 < expiry-now <= 71):
            raise ValueError('invalid clock')
    gate = maintenance(snap['history'],now) if pi else None
    supply = rail(now) if pi else None
    if gate=='ready' and supply!='normal':
        gate = 'power-watch-blocked'
    if action=='plan':
        return dict(revision=sha(before),changes=changes,gate=gate,supply=supply,
                    messages=row.get('bms_messages'),clock=row.get('clock_valid'),
                    pct=row.get('battery_pct') if gate not in (None,'unknown') else None)
    if expected!=sha(before) or (pi and gate!='ready'):
        raise ValueError('release or battery changed')
    if action=='rollback':
        a,b = json.loads(regular(root,LAST))
        if b!=expected:
            raise ValueError('rollback version mismatch')
        after = load(root,a)
    elif action=='apply' and changes:
        for name in changes:
            cache(root,regular(root,name))
            cache(root,values[name])
            sums[name] = sha(values[name])
        after = ''.join(v+'  '+n+'\n' for n,v in sorted(sums.items())).encode()
    else:
        raise ValueError('no release to install')
    transition(root,allowed,before,after)
    return dict(revision=sha(after))


def check_host(root, role):
    groups = ['health']
    if role!='pi':
        groups += ['aligned','clock']
        settings = regular(root,FRONT+'camera.env').decode().splitlines()
        if 'ROS_IP=192.168.123.'+role[-2:] not in settings:
            raise ValueError('unexpected camera board')
    for group in groups:
        unit = '.config/systemd/user/komatachi-'+group+'.service'
        guard = '[Service]\nExecStartPre=/usr/bin/python3 -B %h/'+BASE+'recover.py '+group+'\n'
        if regular(root,unit+'.d/20-recover.conf')!=guard.encode():
            raise ValueError('unexpected service guard '+group)


def remote(*args):
    root = Path.home().resolve()
    fd = os.open(str(root/BASE),os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        fcntl.flock(fd,fcntl.LOCK_EX | fcntl.LOCK_NB)
        check_host(root,args[0])
        if args[0]=='pi':
            audit_startup(root)
        result = run(root,*args)
        if args[0]=='pi':
            result['startup'] = 'baseline matched'
        print(json.dumps(result))
    finally:
        os.close(fd)
