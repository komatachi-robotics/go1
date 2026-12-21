#!/bin/bash
set -euo pipefail
dir=$(mktemp -d)
trap 'rm -rf -- "$dir"' EXIT
cp robot/health/{power,watchdog}.py "$dir/"
cmd=(ssh -oBatchMode=yes -oStrictHostKeyChecking=yes -oConnectTimeout=5 pi)
if [[ -n "${GO1_TRANSPORT:-}" ]]; then cmd=("$GO1_TRANSPORT/pi"); fi
script=$(cat robot/health/start_watch.sh)
(cd "$dir"; shasum -a 256 *.py > SHA256SUMS; COPYFILE_DISABLE=1 tar -cf - *.py SHA256SUMS) | "${cmd[@]}" "$script"
