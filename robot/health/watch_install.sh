#!/bin/bash
set -euo pipefail
dir=$(mktemp -d)
trap 'rm -rf -- "$dir"' EXIT
cp robot/health/{power,watchdog}.py "$dir/"
cmd=(ssh -oBatchMode=yes -oStrictHostKeyChecking=yes -oConnectTimeout=5 pi)
if [[ -n "${GO1_TRANSPORT:-}" ]]; then cmd=("$GO1_TRANSPORT/pi"); fi
files=(power.py watchdog.py)
script=$(cat robot/health/start_watch.sh)
if [[ "${1:-}" = persist ]]; then
    files+=(komatachi-pack-watch.service)
    cp robot/health/komatachi-pack-watch.service "$dir/"
    script=$(cat robot/health/persist_watch.sh)
fi
(cd "$dir"; shasum -a 256 "${files[@]}" > SHA256SUMS
 COPYFILE_DISABLE=1 tar -cf - "${files[@]}" SHA256SUMS) | "${cmd[@]}" "$script"
