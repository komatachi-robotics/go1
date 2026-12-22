#!/bin/bash
# Bounded diagnostic run only. The receiver has no IP sockets or transmit calls.
set -euo pipefail
seconds=${GO1_SECONDS:-20}
[[ "$seconds" =~ ^[1-9][0-9]{0,7}$ ]] || exit 2
cmd=(ssh -oBatchMode=yes -oStrictHostKeyChecking=yes -oConnectTimeout=5 pi)
if [[ -n "${GO1_TRANSPORT:-}" ]]; then cmd=("$GO1_TRANSPORT/pi"); fi
"${cmd[@]}" "sudo -n systemd-run --quiet --wait --pipe -p User=pi -p AmbientCapabilities=CAP_NET_RAW -p CapabilityBoundingSet=CAP_NET_RAW -p NoNewPrivileges=yes -p RestrictAddressFamilies=AF_PACKET -p 'SystemCallFilter=~sendto sendmsg sendmmsg' -p RuntimeMaxSec=$((seconds+5)) /usr/bin/python3 -IB - --live --seconds $seconds" < deploy/health/state_bms.py
