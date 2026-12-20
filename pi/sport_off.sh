#!/bin/bash
# Stop Unitree's sport controller and its keeper. Match by exact process name, never by command line.
for p in $(pgrep -x keep_sport_aliv); do sudo -n kill "$p"; done
for p in $(ps -eo pid=,args= | awk '$2=="/bin/bash" && $3=="./keep_sport_alive.sh"{print $1} $2=="sudo" && $3=="./keep_sport_alive.sh"{print $1}'); do sudo -n kill "$p"; done
sleep 0.3
sudo -n pkill -x Legged_sport
sleep 1
if ps -eo args= | grep -q -E "^(\./bin/Legged_sport|/bin/bash \./keep_sport_alive\.sh)"; then echo "CONTROLLER STILL RUNS"; ps -eo pid=,args= | grep -E "Legged|keep_sport" | grep -v grep; else echo "unitree controller stopped"; fi
