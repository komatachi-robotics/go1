#!/bin/bash
# Receive watchdog and power.py from the operator over trusted SSH.
set -euo pipefail
umask 077
cd "$XDG_RUNTIME_DIR"
test "$(id -un)" = pi
test -f "$HOME/go1/front-v1/cloud_maps.py"
test -f komatachi-health.json
unit=komatachi-pack-watch
dir=$(mktemp -d "$XDG_RUNTIME_DIR/pack-watch.XXXXXXXX")
trap 'rm -rf -- "$dir"' EXIT
cd "$dir"
tar -mxf - power.py watchdog.py SHA256SUMS
sha256sum --quiet -c SHA256SUMS
if ! systemctl --user is-active --quiet "$unit"; then
    systemd-run --user --quiet --unit="$unit" -p NoNewPrivileges=yes -p UMask=0077 \
        -p Nice=15 -p Restart=on-failure -p RestartSec=5 -p WorkingDirectory="$dir" \
        /usr/bin/python3 -EsB "$dir/watchdog.py"
    trap - EXIT
    sleep 2
fi
systemctl --user is-active "$unit"
cat "$XDG_RUNTIME_DIR/komatachi-pack-watch.json"
echo
