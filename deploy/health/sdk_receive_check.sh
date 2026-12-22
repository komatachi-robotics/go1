#!/bin/bash
# Run in a private temporary directory on the Pi. No actuator interfaces.
set -euo pipefail
umask 077
sdk="$HOME/Unitree/sdk/unitree_legged_sdk"
lib="$sdk/lib/libunitree_legged_sdk_arm64.so"
echo "6d6221004062967a1ca94e0bcbe88cfb2e634efe1f5a6094068002cc631fc9f1  $lib" | sha256sum --quiet -c -
tmp=$(mktemp -d "$XDG_RUNTIME_DIR/sdk-rx.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cd "$tmp"
export TMPDIR="$tmp"
cat > check.cc
nice -n 15 g++ -std=c++14 -I"$sdk/include" check.cc "$lib" -Wl,-rpath,"$sdk/lib" -pthread -o check
sudo -n systemd-run --quiet --wait --pipe -p User=pi -p WorkingDirectory="$tmp" \
    -p PrivateNetwork=yes -p PrivateDevices=yes -p NoNewPrivileges=yes \
    -p 'RestrictAddressFamilies=AF_INET AF_UNIX' -p RuntimeMaxSec=8 \
    -p 'SystemCallFilter=~sendto sendmsg sendmmsg' -p SystemCallErrorNumber=EPERM \
    /usr/bin/strace -f -qq -e trace=network -o "$tmp/trace" "$tmp/check"
grep -E 'socket\(|connect\(|bind\(' trace
if grep -E 'send(to|msg|mmsg)\(' trace; then exit 1; fi
echo "receive syscalls $(grep -cE 'recv(from|msg|mmsg)\(' trace), send attempts 0"
