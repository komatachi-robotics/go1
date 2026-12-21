#!/bin/bash
# Receive an archive containing just the diagnostic sources and SHA256SUMS.
set -euo pipefail
umask 077
dir=$(mktemp -d "$XDG_RUNTIME_DIR/komatachi-stage.XXXXXXXX")
trap 'rm -rf -- "$dir"' EXIT
cd "$dir"
tar -mxf -
sha256sum --quiet -c SHA256SUMS
python3 -B deploy.py
systemctl --user daemon-reload
systemctl --user enable komatachi-health.service
systemctl --user restart komatachi-health.service
if test -f "$HOME/go1/front-v1/camera.env"; then
    systemctl --user restart komatachi-clock.service komatachi-aligned.service
fi
