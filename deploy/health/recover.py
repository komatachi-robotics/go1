"""Repair empty/missing diagnostic files only at user service startup."""
import hashlib
from pathlib import Path
import stat
import sys

from install_file import install

BASE = 'go1/health-v1/'
CLOUD = 'go1/releases/cloud-check-v3/cloud_map'
GROUPS = {
    'health': (BASE+'health.py',BASE+'power.py',),
    'clock': ('go1/front-v1/sync.py',),
    'aligned': ('go1/front-v1/aligned.py',),
    'clouds': ('go1/front-v1/cloud_check.py','go1/front-v1/cloud_maps.py',CLOUD),
}


def digest(data):
    return hashlib.sha256(data).hexdigest()


def verify(root, group, provision=False):
    base = root/BASE
    sums = {}
    for line in (base/'health.sha256').read_text().splitlines():
        expected, name = line.split(None, 1)
        if name in sums or len(expected) != 64 or any(c not in '0123456789abcdef' for c in expected):
            raise ValueError('bad diagnostic manifest')
        sums[name] = expected
    pending = []
    for name in GROUPS[group]:
        expected = sums[name]
        dest = root/name
        copy = base/('backup-'+expected)
        if dest.is_symlink() or dest.parent.resolve() != dest.parent or copy.is_symlink():
            raise ValueError('refusing redirected path '+name)
        if dest.exists() and not stat.S_ISREG(dest.stat().st_mode):
            raise ValueError('not a regular file '+name)
        data = dest.read_bytes() if dest.exists() else b''
        if data and digest(data) != expected:
            raise ValueError('preserving nonempty mismatch '+name)
        if provision:
            if not data:
                raise ValueError('missing source '+name)
            if not copy.exists() or digest(copy.read_bytes()) != expected:
                install(copy,data,expected)
        elif not data:
            payload = copy.read_bytes()
            if not payload or digest(payload) != expected:
                raise ValueError('invalid recovery copy '+name)
            pending.append((dest,payload,expected,0o700 if name == CLOUD else 0o600))
    for dest,payload,expected,mode in pending:
        if dest.is_symlink() or (dest.exists() and dest.stat().st_size):
            raise ValueError('file changed before recovery')
        install(dest,payload,expected,mode)
        print('restored',dest)
    return len(pending)


if __name__ == '__main__':
    verify(Path.home(),sys.argv[1])
