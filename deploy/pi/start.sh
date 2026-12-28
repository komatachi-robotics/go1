#!/bin/bash
# On the Mac: our controller on the robot. It starts by itself at power-on, and updates cannot leave a broken version.
#   deploy/pi/start.sh watch    without motor permission: page, map, lights. Starts now and after each power-on
#   deploy/pi/start.sh drive    WITH motor permission, from the next power-on. The handheld remote then makes it stand and walk
#   deploy/pi/start.sh update   the version built here; the mode stays
#   deploy/pi/start.sh back     the version before
#   deploy/pi/start.sh off      not any more. Stops it now: a standing robot sinks down
#   deploy/pi/start.sh state
# Build first: make arm. GO1_PI: address, default pi@192.168.1.182. Unitree's controller must not run at power-on (docs/hardware.md).
set -e
cd "$(dirname "$0")/../.."; mode=$1
O=(-o BatchMode=yes -o ConnectTimeout=8 -o LogLevel=ERROR -o StrictHostKeyChecking=accept-new)
PI=${GO1_PI:-pi@192.168.1.182}; D=/home/pi/go1/service; bin=${CARGO_TARGET_DIR:-target}/aarch64-unknown-linux-gnu/release
pi() { ssh -n "${O[@]}" "$PI" "$1"; }
case $mode in
  watch|drive|update)
    if pi "grep -qE '^(sportMode|triggerSport)' ~/Unitree/autostart/.startlist.sh"; then echo "Unitree's controller starts at power-on: two controllers cannot run together"; exit 1; fi
    if [ "$mode" = update ] && ! pi "test -L $D/current"; then echo "nothing installed yet: $0 watch"; exit 1; fi
    new=$(mktemp -d); trap 'rm -rf "$new"' EXIT
    cp "$bin"/go1-{start,core,policy} "$bin/go1d" models/{walk,jump,rise,balance}.bin deploy/pi/go1.env deploy/pi/go1@.service deploy/pi/switch.py "$new/"
    (cd "$new" && shasum -a 256 -- * > ../sums.$$ && mv ../sums.$$ SHA256SUMS)
    name=$(git rev-parse --short HEAD)-$(shasum -a 256 "$new/SHA256SUMS" | cut -c1-8)
    pi "mkdir -p $D/versions/$name"
    rsync -rtp --chmod=Du=rwx,go=rx -e "ssh ${O[*]}" "$new/" "$PI:$D/versions/$name/"
    [ "$mode" = update ] && mode=
    pi "python3 -B $D/versions/$name/switch.py to $name $mode";;
  back|state) pi "python3 -B $D/current/switch.py $mode; [ $mode = back ] || journalctl -u 'go1@*' -n 5 -o cat 2>/dev/null";;
  off) pi "sudo -n systemctl disable -q --now go1@watch go1@drive; echo off";;
  *) sed -n '2,9p' "$0"; exit 1;;
esac
