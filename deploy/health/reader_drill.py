"""Integration test of the unmodified health monitor with a private test home."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

from status import report


def main():
    boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    script = Path(__file__).resolve().with_name('health.py')
    with tempfile.TemporaryDirectory() as folder:
        root = Path(folder)
        (root/'health.sha256').write_text('')
        env = dict(os.environ, HOME=folder,XDG_RUNTIME_DIR=folder,GO1_READER_PACK_ID='test')
        child = subprocess.Popen([sys.executable,'-B',str(script)],env=env,cwd=folder)
        try:
            seen = []
            start = time.monotonic()
            for seq in range(38):
                if child.poll() is not None:
                    raise RuntimeError('monitor stopped')
                now = time.monotonic()
                if now-start < 25:
                    tmp = root/'update'
                    tmp.write_text(json.dumps(dict(pack_id='test',boot_id=boot,valid=True,
                                                   sequence=seq,sample_s=now,soc=23)))
                    os.replace(str(tmp),str(root/'go1-pack.json'))
                snap = root/'komatachi-health.json'
                if snap.exists():
                    row = report(json.loads(snap.read_text()),time.monotonic())
                    if not seen or row['battery_status'] != seen[-1]:
                        seen.append(row['battery_status'])
                        print('simulated',seen[-1],row['sample']['battery_pct'],flush=True)
                        if seen == ['low_unconfirmed','low','unknown']:
                            if row['sample']['battery_pct'] is not None:
                                raise RuntimeError('stale percentage')
                            return
                time.sleep(1)
            raise RuntimeError('unexpected transitions %r' % seen)
        finally:
            child.terminate()
            child.wait(timeout=3)


if __name__ == '__main__':
    main()
