#!/bin/bash
# Stop Unitree programs we do not use, after Unitree's start scripts have run.
# Matches exact process names only (a command-line match can hit this script itself).
# Usage: go1-trim.sh "<name>,<name>,..."   A name with a space is matched against the whole command line, exactly.       Undo: systemctl disable go1-trim, then reboot.
sleep 90
IFS=, read -ra names <<< "$1"
for name in "${names[@]}"; do
  for i in 1 2 3; do
    if [[ "$name" == *" "* ]]; then pids=$(pgrep -x -f "$name"); else pids=$(pgrep -x "$name"); fi
    [ -n "$pids" ] || break
    kill $pids; sleep 2
  done
  { [[ "$name" == *" "* ]] && pgrep -x -f "$name" || pgrep -x "$name"; } >/dev/null && echo "go1-trim: $name still runs" || echo "go1-trim: $name stopped"
done
