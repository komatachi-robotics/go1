#!/bin/bash
# On the Mac: put the camera programs on the three camera computers, and stop those of Unitree there and on the Pi.
#   cameras/install.sh on MAPS_DIRECTORY    our cameras, now and after each power-on
#   cameras/install.sh off                  Unitree's cameras again, after the next power-on
#   cameras/install.sh state
# Goes through the Raspberry Pi (GO1_PI, default pi@192.168.1.182) with your SSH key. Nothing of Unitree is
# deleted; only its start list skips the programs that ours replace (unitree-list.sh).
set -e
here=$(cd "$(dirname "$0")" && pwd); mode=$1; maps=$2
O=(-o BatchMode=yes -o ConnectTimeout=8 -o LogLevel=ERROR -o StrictHostKeyChecking=accept-new)
on() { ssh "${O[@]}" -o "ProxyCommand=ssh ${O[*]} -W %h:%p ${GO1_PI:-pi@192.168.1.182}" "unitree@192.168.123.$1" "$2"; }
pi() { ssh "${O[@]}" "${GO1_PI:-pi@192.168.1.182}" "$1"; }
case $mode in
  on) pi 'mkdir -p ~/.config/systemd/user; cat > ~/.config/systemd/user/quiet.service; systemctl --user daemon-reload; systemctl --user disable -q --now komatachi-clouds 2>/dev/null; systemctl --user enable -q quiet; systemctl --user restart quiet; echo Pi: on' < "$here/quiet.service";;
  off) pi 'systemctl --user disable -q --now quiet; systemctl --user enable -q komatachi-clouds 2>/dev/null; echo Pi: off, restart the robot' < /dev/null;;
esac
for board in "13 1 2" "14 3 4" "15 5"; do
  set -- $board; h=$1; shift; units=$(printf 'eye@%s ' "$@")
  case $mode in
    on) [ -f "$maps/camera$1.map" ] || { echo "no $maps/camera$1.map: see make_maps.py"; exit 1; }
      tar -cf - -C "$here/.." cameras -C "$(cd "$maps/.." && pwd)" "$(basename "$maps")" | on "$h" "set -e; mkdir -p ~/go1/eyes ~/.config/systemd/user; cd ~/go1/eyes; tar xmf - 2>/dev/null
        [ $(basename "$maps") = maps ] || { rm -rf maps; mv $(basename "$maps") maps; }
        pkill -x eye || true; bash cameras/build.sh; cp cameras/eye@.service cameras/quiet.service ~/.config/systemd/user/; sync
        systemctl --user daemon-reload; systemctl --user disable --now komatachi-aligned 2>/dev/null || true
        bash cameras/unitree-list.sh ours
        systemctl --user enable -q $units quiet; systemctl --user restart quiet $units; echo board $h: on";;
    off) on "$h" "systemctl --user disable -q --now $units quiet; systemctl --user enable -q komatachi-aligned 2>/dev/null; bash ~/go1/eyes/cameras/unitree-list.sh theirs; echo board $h: off, restart the robot" < /dev/null;;
    state) on "$h" "for u in $units; do echo \$u \$(systemctl --user is-active \$u) \$(journalctl --user -u \$u -n 1 -o cat 2>/dev/null); done; uptime" < /dev/null;;
    *) sed -n '2,8p' "$0"; exit 1;;
  esac
done
