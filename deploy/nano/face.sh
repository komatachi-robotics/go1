#!/bin/bash
# On the Mac: our lights and speaker program on the camera computer in the head. First: make arm.
#   deploy/nano/face.sh on | off | state        `off` and a restart of the robot bring Unitree's programs back
set -e
here=$(cd "$(dirname "$0")" && pwd); target=${CARGO_TARGET_DIR:-$here/../../target}/aarch64-unknown-linux-gnu/release
O=(-o BatchMode=yes -o ConnectTimeout=8 -o LogLevel=ERROR -o StrictHostKeyChecking=accept-new)
on() { ssh "${O[@]}" -o "ProxyCommand=ssh ${O[*]} -W %h:%p ${GO1_PI:-pi@192.168.1.182}" unitree@192.168.123.13 "$1"; }
case $1 in
  on) tar -cf - -C "$target" go1-face -C "$here" go1-face.service | on 'set -e; mkdir -p ~/go1 ~/.config/systemd/user /dev/shm/face; cd /dev/shm/face; tar xmf - 2>/dev/null
      mv go1-face ~/go1/go1-face.new; mv ~/go1/go1-face.new ~/go1/go1-face; mv go1-face.service ~/.config/systemd/user/; sync
      systemctl --user daemon-reload; systemctl --user enable -q go1-face; systemctl --user restart go1-face; sleep 1; systemctl --user is-active go1-face';;
  off) on 'systemctl --user disable -q --now go1-face; echo off' < /dev/null;;
  state) on 'systemctl --user is-active go1-face; journalctl --user -u go1-face -n 5 -o cat 2>/dev/null' < /dev/null;;
  *) sed -n '2,3p' "$0"; exit 1;;
esac
