"""Plan, monitor or update the four Go1 user diagnostics over trusted SSH."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import functools
from pathlib import Path
import subprocess
import sys
import time
import release

HERE = Path(__file__).resolve().parent
HOSTS = ('nano15','nano14','nano13','pi')


@functools.lru_cache(maxsize=4)
def bundle(host):
    sources = {n:(HERE/Path(n).name).read_text() for n in release.COMMON}
    if host!='pi':
        sources.update({n:(HERE.parent/'stereo'/Path(n).name).read_text() for n in release.CAMERA})
    # Send trusted sources over stdin. No archive unpacking or remote staging.
    body = (HERE/'release.py').read_text()
    for module,func in [('startup_audit','audit_startup'),('power','maintenance'),('install_file','install')]:
        code = (HERE/(module+'.py')).read_text().split("if __name__ ==")[0]
        body = body.replace('from '+module+' import '+func,code)
    return body,sources


def program(host, action, expected):
    body,sources = bundle(host)
    return body+'\nremote('+repr(host)+','+repr(action)+','+repr(sources)+','+repr(expected)+')\n'


def request(directory, host, action='plan', expected=None):
    cmd = ([str(directory/host)] if directory else
           ['ssh','-oBatchMode=yes','-oStrictHostKeyChecking=yes','-oConnectTimeout=5',host])
    result = subprocess.run(cmd+['python3 -IB -'],input=program(host,action,expected).encode(),
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE,timeout=125)
    if result.returncode:
        raise RuntimeError(host+' '+(result.stderr.decode(errors='replace').strip() or 'SSH failed')[-300:])
    return json.loads(result.stdout)


def rollout(call, action, host=None):
    if action=='recover':
        if not host:
            raise ValueError('recover needs --host')
        print(host,call(host,'recover'))
        return True
    targets = (host,) if host else HOSTS
    with ThreadPoolExecutor(max_workers=4) as pool:
        plans = dict(zip(HOSTS,pool.map(call,HOSTS)))
    for name,p in plans.items():
        state = ('battery '+p['gate']+' messages='+str(p['messages']) if name=='pi' else 'clock valid')
        if p.get('startup'):
            state += ' startup='+p['startup']
        if p.get('supply'):
            state += ' Pi_supply='+p['supply']
        if p.get('pct') is not None:
            state += ' '+str(p['pct'])+'%'
        print(name,p['revision'][:12],state,'changes',','.join(p['changes']) or 'none',flush=True)
    if plans['pi']['gate']!='ready':
        print('BLOCKED: battery '+plans['pi']['gate'],file=sys.stderr,flush=True)
        return False
    if action=='plan':
        return True
    if action=='rollback' and not host:
        raise ValueError('rollback needs --host')
    for name in targets:
        p = plans[name]
        if action=='apply' and not p['changes']:
            continue
        if call('pi')['gate']!='ready':
            raise RuntimeError('battery gate closed before '+name)
        print(name,call(name,action,p['revision']),flush=True)
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=['plan','watch','apply','rollback','recover'],nargs='?',default='plan')
    parser.add_argument('--host',choices=HOSTS)
    parser.add_argument('--transport-dir',type=Path,help='directory of trusted SSH wrapper executables')
    args = parser.parse_args()
    def call(*a):
        return request(args.transport_dir,*a)
    while True:
        try:
            ok = rollout(call,'plan' if args.action=='watch' else args.action,args.host)
            if args.action!='watch':
                return 0 if ok else 1
        except (RuntimeError,ValueError,OSError,subprocess.TimeoutExpired) as exc:
            print('BLOCKED',exc,file=sys.stderr,flush=True)
            if args.action!='watch':
                return 2
        time.sleep(10)


if __name__=='__main__':
    sys.exit(main())
