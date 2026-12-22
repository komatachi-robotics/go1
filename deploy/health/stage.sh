#!/bin/bash
# Receive an archive containing just the diagnostic sources and SHA256SUMS.
set -euo pipefail
umask 077
dir=$(mktemp -d "$XDG_RUNTIME_DIR/komatachi-stage.XXXXXXXX")
trap 'rm -rf -- "$dir"' EXIT
cd "$dir"
tar -mxf -
sha256sum --quiet -c SHA256SUMS
refresh=0
if test -f "$HOME/go1/front-v1/camera.env"; then
    for script in aligned.py sync.py; do
        cmp -s "$script" "$HOME/go1/front-v1/$script" || refresh=1
    done
fi
python3 -B deploy.py
systemctl --user daemon-reload
systemctl --user enable komatachi-health.service
systemctl --user restart komatachi-health.service
if test "$refresh" = 1; then
    systemctl --user restart komatachi-clock.service komatachi-aligned.service
fi
