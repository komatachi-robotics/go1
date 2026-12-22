"""Switch the Pi diagnostic worker between the two tested Linux ARM64 builds."""
import argparse
from pathlib import Path
from install_file import install
from recover import BASE, CLOUD, digest, verify

OLD = '13bd961accf0b52774953c7f8c05a927b4dcb06dccc27ed0c0be1b7380a07d66'
NEW = '7925ab7194b59e531e31b2e1dcd0bb3c9fd99dc55098b46719fd8551e2ad84c4'


def switch(root, payload):
    target = root/CLOUD
    base = root/BASE
    new = digest(payload)
    if new not in (OLD,NEW):
        raise ValueError('unverified worker')
    if target.resolve()!=target or base.resolve()!=base or not target.is_file():
        raise ValueError('unexpected path')
    current = target.read_bytes()
    old = digest(current)
    if old not in (OLD,NEW):
        raise ValueError('unexpected installed worker')
    manifests = []
    for path,name in [(base/'health.sha256',CLOUD),(target.parent/'SHA256SUMS',target.name)]:
        if path.is_symlink():
            raise ValueError('unexpected manifest link')
        lines = path.read_text().splitlines(True)
        matches = [i for i,line in enumerate(lines) if line.split(None,1)[1].strip()==name]
        if len(matches)!=1 or lines[matches[0]].split()[0] not in (OLD,NEW):
            raise ValueError('unexpected worker manifest')
        lines[matches[0]] = new+'  '+name+'\n'
        manifests.append((path,''.join(lines).encode()))
    # Both copies are durable before the first change. Repeating the operation
    # repairs interrupted switches, including a split pair of manifests.
    for sha,data in ((old,current),(new,payload)):
        backup = base/('backup-'+sha)
        if backup.is_symlink() or (backup.exists() and digest(backup.read_bytes())!=sha):
            raise ValueError('invalid recovery copy')
        if not backup.exists():
            install(backup,data,sha)
    if old!=new:
        install(target,payload,new,0o700)
    for path,data in manifests:
        if path.read_bytes()!=data:
            install(path,data,digest(data))
    verify(root,'clouds')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('worker',type=Path)
    args = parser.parse_args()
    switch(Path.home(),args.worker.read_bytes())
