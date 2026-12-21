#!/bin/bash
# Bounded diagnostic run only. The receiver has no IP sockets or transmit calls.
set -euo pipefail
seconds=${GO1_SECONDS:-20}
[[ "$seconds" =~ ^[1-9][0-9]{0,2}$ ]] && ((seconds<=300)) || exit 2
cmd=(ssh -oBatchMode=yes -oStrictHostKeyChecking=yes -oConnectTimeout=5 pi)
if [[ -n "${GO1_TRANSPORT:-}" ]]; then cmd=("$GO1_TRANSPORT/pi"); fi
"${cmd[@]}" "test -f ~/go1/front-v1/cloud_maps.py && sudo -n systemd-run --quiet --wait --pipe -p User=pi -p AmbientCapabilities=CAP_NET_RAW -p CapabilityBoundingSet=CAP_NET_RAW -p NoNewPrivileges=yes -p RestrictAddressFamilies=AF_PACKET -p 'SystemCallFilter=~sendto sendmsg sendmmsg' -p RuntimeMaxSec=$((seconds+5)) /usr/bin/python3 -IB - --live --seconds $seconds" < robot/health/state_bms.py
