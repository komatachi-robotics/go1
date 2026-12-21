"""Install user diagnostics only from a verified staging directory."""
import hashlib
from pathlib import Path
from install_file import install
import subprocess
from recover import verify, CLOUD
from upgrade_cloud import OLD, NEW

root = Path.home()
pi = (root/'go1/front-v1/cloud_maps.py').exists()
units = '.config/systemd/user/komatachi-'
base = 'go1/health-v1/'
front = 'go1/front-v1/'
folder = root/base
folder.mkdir(mode=0o700,exist_ok=True)
files = {units+'health.service':'komatachi-health.service'}
for name in ('power.py','install_file.py','recover.py','status.py','health.py'):
    files[base+name] = name
checks = {}

if pi:
    worker_hash = hashlib.sha256((root/CLOUD).read_bytes()).hexdigest()
    if worker_hash not in (OLD,NEW):
        raise ValueError('unexpected Pi worker')
    checks = {front+'cloud_maps.py':'cloud_maps.py',front+'cloud_check.py':'cloud_check.py',
              units+'clouds.service':'cloud_maps.service'}
else:
    checks = {units+'clock.service':'sync.service',units+'aligned.service':'aligned.service'}
    files.update({front+'sync.py':'sync.py',front+'aligned.py':'aligned.py'})


def digest(payload):
    return hashlib.sha256(payload).hexdigest()


def put(target, data):
    if target.exists() and target.read_bytes() == data:
        return
    install(target, data, digest(data))


for name, source in checks.items():
    if (root/name).read_bytes() != Path(source).read_bytes():
        raise ValueError('unexpected installed file '+name)

for name, source in files.items():
    target = root/name
    if name.startswith(front):
        backup = folder/(source+'.original')
        if not backup.exists():
            originals = {'sync.py':'ed7cad3cd320a06795190e324702e6ece4cd25ea8db60cc7fc5c86de5e0f734d',
                         'aligned.py':'8995c5f14fb16934c3b31279c15f99510aa98eec55a10e889ca2f1e3e001c3d5'}
            install(backup,target.read_bytes(),originals[source])
        current = target.read_bytes()
        # The previous verified RAM-backed sync release, before the
        # shorter refresh interval. Preserve unknown local modifications.
        prior_sync = (source == 'sync.py' and digest(current) in {
            '9e01249455f234c0e6b679249ee2214c780d1a6ce0159c2478dfb9c64cf3cab7',
            'ae590810f0578c78605dfaf1cef7577355fd6eefbd5c018b40bc424d718431e4'})
        if not prior_sync and current not in (backup.read_bytes(),Path(source).read_bytes()):
            raise ValueError('unexpected local change '+name)
    put(target,Path(source).read_bytes())
checks.update(files)
manifest = ''.join(digest(Path(src).read_bytes())+'  '+name+'\n'
                   for name,src in sorted(checks.items()))
if pi:
    manifest += worker_hash+'  '+CLOUD+'\n'
put(folder/'health.sha256',manifest.encode())
subprocess.check_call(['sha256sum','-c',str(folder/'health.sha256')],cwd=str(root))

for group in (['health','clouds'] if pi else ['health','clock','aligned']):
    verify(root,group,provision=True)
    guard = root/(units+group+'.service.d/20-recover.conf')
    guard.parent.mkdir(mode=0o700,exist_ok=True)
    config = ('[Service]\nExecStartPre=/usr/bin/python3 -B %h/go1/health-v1/recover.py '
              +group+'\n').encode()
    if guard.exists() and guard.read_bytes() != config:
        raise ValueError('unexpected local service customization')
    put(guard,config)
