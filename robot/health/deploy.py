"""Install user diagnostics only from a verified staging directory."""
import hashlib
from pathlib import Path
from install_file import install
import subprocess

root = Path.home()
pi = (root/'go1/front-v1/cloud_maps.py').exists()
units = '.config/systemd/user/komatachi-'
base = 'go1/health-v1/'
front = 'go1/front-v1/'
folder = root/base
folder.mkdir(mode=0o700,exist_ok=True)
files = {base+'health.py':'health.py', units+'health.service':'komatachi-health.service'}
checks = {}

if pi:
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
        if target.read_bytes() not in (backup.read_bytes(),Path(source).read_bytes()):
            raise ValueError('unexpected local change '+name)
    put(target,Path(source).read_bytes())
checks.update(files)
manifest = ''.join(digest(Path(src).read_bytes())+'  '+name+'\n'
                   for name,src in sorted(checks.items()))
if pi:
    manifest += '13bd961accf0b52774953c7f8c05a927b4dcb06dccc27ed0c0be1b7380a07d66  go1/releases/cloud-check-v3/cloud_map\n'
put(folder/'health.sha256',manifest.encode())
subprocess.check_call(['sha256sum','-c',str(folder/'health.sha256')],cwd=str(root))
