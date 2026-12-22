"""Offline-only four-process shutdown exercise. No OS or battery controls."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from power import IndependentPack, advisory

NANOS = ('nano13','nano14','nano15')
ALL = NANOS + ('pi',)


def valid_time(value):
    return type(value) in (int,float) and 0 <= value < float('inf')


def permitted(rows, now, supported, inhibited):
    if not valid_time(now) or not isinstance(rows,(list,tuple)):
        return False
    if supported is not True or inhibited is not True or len(rows) < 3:
        return False
    recent = rows[-3:]
    if any(not isinstance(row,dict) or
           type(row.get('battery_pct')) is not int or
           not valid_time(row.get('bms_received_s')) or
           not valid_time(row.get('uptime_s')) for row in recent):
        return False
    if advisory(recent) != 'low':
        return False
    for row in recent:
        if (row.get('bms_feed') != 'independent'
                or not 0 <= row['battery_pct'] <= 25
                or not 0 <= row['uptime_s']-row['bms_received_s'] <= 5):
            return False
    return (0 <= now-recent[-1]['uptime_s'] <= 5 and 0 <= now-recent[-1]['bms_received_s'] <= 5 and
            all(a['bms_received_s'] < b['bms_received_s'] for a,b in zip(recent,recent[1:])))


def coordinate(call, ready):
    # A missing acknowledgement never counts as a successful exit.
    events = []
    for phase, nodes in (('prepare',ALL), ('exit',NANOS), ('exit',('pi',))):
        try:
            allowed = ready()
        except Exception:
            return events, 'blocked'
        if allowed is not True:
            return events, 'blocked'
        with ThreadPoolExecutor(max_workers=len(nodes)) as pool:
            jobs = [pool.submit(call,name,phase) for name in nodes]
            ok = [job.exception() is None and job.result() == (name,phase)
                  for job,name in zip(jobs,nodes)]
        events.extend((name,phase) for name,accepted in zip(nodes,ok) if accepted)
        if not all(ok):
            return events, 'incomplete'
    return events, 'drill_complete'


def worker():
    # Write only to the disposable child's own directory and pipe.
    import hashlib
    from install_file import install
    name = Path.cwd().name
    if name not in ALL or sys.stdin.readline().strip() != 'prepare':
        return 2
    data = name.encode()
    install(Path('checkpoint'),data,hashlib.sha256(data).hexdigest())
    print(name,'prepare',flush=True)
    if sys.stdin.readline().strip() != 'exit':
        return 3
    print(name,'exit',flush=True)
    return 0


def exercise():
    import select
    with tempfile.TemporaryDirectory() as tmp:
        base = Path(tmp)
        fixture = base/'sample.json'
        reader = IndependentPack(fixture,'fixture','test-boot')
        rows = []
        # Synthetic snapshots at ten-second intervals on a virtual clock.
        for seq, pct in enumerate((25,24,23)):
            stamp = 10*seq
            fixture.write_text(json.dumps(dict(pack_id='fixture',boot_id='test-boot',
                                               valid=True,sequence=seq,sample_s=stamp,soc=pct)))
            rows.append(dict(uptime_s=stamp,battery_pct=reader.read(stamp),
                             bms_feed='independent',bms_received_s=stamp))
        children = {}
        def call(name,phase):
            child = children[name]
            try:
                child.stdin.write(phase+'\n')
                child.stdin.flush()
                if not select.select([child.stdout],[],[],3)[0]:
                    return None
                reply = tuple(child.stdout.readline().split())
                if (base/name/'checkpoint').read_bytes() != name.encode():
                    return None
                if phase == 'exit' and child.wait(timeout=2) != 0:
                    return None
                return reply
            except (OSError,subprocess.TimeoutExpired):
                return None
        try:
            for name in ALL:
                (base/name).mkdir()
                children[name] = subprocess.Popen(
                    [sys.executable,'-B',str(Path(__file__).resolve()),'--worker'],
                    cwd=str(base/name),stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                    universal_newlines=True)
            start = time.monotonic()
            return coordinate(call,lambda: permitted(rows,20+time.monotonic()-start,True,True))
        finally:
            for child in children.values():
                if child.poll() is None:
                    child.terminate()
                child.wait(timeout=3)
                child.stdin.close()
                child.stdout.close()


if __name__ == '__main__':
    if sys.argv[1:] == ['--worker']:
        sys.exit(worker())
    events, result = exercise()
    print(json.dumps(dict(simulated=True,events=events,result=result)))
    sys.exit(0 if result == 'drill_complete' else 1)
