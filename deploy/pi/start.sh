#!/bin/bash
# On the Mac: let our controller start by itself when the robot is switched on.
#   deploy/pi/start.sh watch    without motor permission: page, map, lights. Starts now and after each power-on
#   deploy/pi/start.sh drive    WITH motor permission, from the next power-on. The handheld remote then makes it stand and walk
#   deploy/pi/start.sh off      not any more. Stops it now: a standing robot sinks down
#   deploy/pi/start.sh state
# Build first: make arm. GO1_PI: address, default pi@192.168.1.182. Unitree's controller must not run at power-on (docs/hardware.md).
set -e
cd "$(dirname "$0")/../.."; mode=$1
O=(-o BatchMode=yes -o ConnectTimeout=8 -o LogLevel=ERROR -o StrictHostKeyChecking=accept-new)
PI=${GO1_PI:-pi@192.168.1.182}; D=/home/pi/go1/service; bin=${CARGO_TARGET_DIR:-target}/aarch64-unknown-linux-gnu/release
pi() { ssh -n "${O[@]}" "$PI" "$1"; }
case $mode in
  watch|drive)
    if pi "grep -qE '^(sportMode|triggerSport)' ~/Unitree/autostart/.startlist.sh"; then echo "Unitree's controller starts at power-on: two controllers cannot run together"; exit 1; fi
    if pi "systemctl is-active -q go1@drive"; then echo "go1@drive runs now. Let the robot lie down, then: $0 off"; exit 1; fi
    pi "sudo -n systemctl disable -q --now go1@watch 2>/dev/null; mkdir -p $D"
    rsync -t -e "ssh ${O[*]}" "$bin"/go1-{start,core,policy} "$bin/go1d" models/{walk,jump,rise}.bin deploy/pi/go1.env deploy/pi/go1@.service "$PI:$D/"
    pi "sudo -n cp $D/go1@.service /etc/systemd/system/ && sudo -n systemctl daemon-reload && sudo -n systemctl enable -q go1@$mode && sync"
    if [ "$mode" = watch ]; then pi "sudo -n systemctl start go1@watch"; echo "watch: on"; else echo "drive: from the next power-on"; fi;;
  off) pi "sudo -n systemctl disable -q --now go1@watch go1@drive; echo off";;
  state) pi "for u in watch drive; do echo go1@\$u \$(systemctl is-enabled go1@\$u 2>/dev/null) \$(systemctl is-active go1@\$u); done; journalctl -u 'go1@*' -n 5 -o cat 2>/dev/null";;
  *) sed -n '2,7p' "$0"; exit 1;;
esac
