"""Private Linux PTY exercise of the external monitor, sampler and watchdog."""
import json
import multiprocessing
import os
from pathlib import Path
import pty
import subprocess
import sys
import tempfile
import time

from vedirect import configure,receive
from test_vedirect import frame


def exercise():
    src = Path(__file__).resolve().parent
    with tempfile.TemporaryDirectory() as d:
        root = Path(d)
        (root/'health.sha256').write_text('')
        boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        env = dict(os.environ,HOME=d,XDG_RUNTIME_DIR=d,GO1_READER_PACK_ID='fixture')
        master,slave = pty.openpty()
        workers = []
        reader = multiprocessing.get_context('fork').Process(target=receive,
            args=(slave,0xA389,root/'go1-pack.json',dict(boot_id=boot,pack_id='fixture')))
        try:
            configure(slave)
            reader.start()
            for script in ('health.py','watchdog.py'):
                workers.append(subprocess.Popen([sys.executable,'-B',str(src/script)],env=env,cwd=d))
            observed = []
            for n in range(40):
                if n<25:
                    os.write(master,frame())
                time.sleep(1)
                if not reader.is_alive() or any(p.poll() is not None for p in workers):
                    raise RuntimeError('worker exited')
                watch = json.loads((root/'komatachi-pack-watch.json').read_text())
                if watch['block_updates'] is not True:
                    raise RuntimeError('gate opened')
                health = root/'komatachi-health.json'
                if not health.exists():
                    continue
                snap = json.loads(health.read_text())
                state = (snap['battery_status'],snap['history'][-1]['battery_pct'],watch['battery'])
                if not observed or state!=observed[-1]:
                    print('simulation',state,flush=True)
                    observed.append(state)
                if ('low',23,'low') in observed and state==('unknown',None,'unknown'):
                    return
            raise RuntimeError('missing low or disconnect transition')
        finally:
            for proc in workers:
                proc.terminate()
                proc.wait(timeout=3)
            if reader.is_alive():
                reader.terminate()
                reader.join(3)
            os.close(slave)
            os.close(master)


if __name__=='__main__':
    exercise()
