#!/bin/bash
# On a camera computer: which programs of Unitree start at power-on.
#   unitree-list.sh ours    skip those that our programs replace
#   unitree-list.sh theirs  all as delivered
# Unitree's start script skips each name that begins with # in its list; this uses only that. The first copy is kept.
# The cameras need one of these programs once after power-on: wake.sh runs it.
set -e
list=${UNITREE_LIST:-$HOME/Unitree/autostart/.startlist.sh}
[ -f "$list" ] || { echo "no $list"; exit 0; }
[ -f "$list.unitree" ] || cp -p "$list" "$list.unitree"
case $1 in
  ours) sed -E 's/^(gencamparams|camerarosnode|imageai|wsaudio|faceLightServer|faceLightMqtt)$/#\1/' "$list.unitree" > "$list.new";;
  theirs) cp "$list.unitree" "$list.new";;
  *) sed -n '2,5p' "$0"; exit 1;;
esac
chmod --reference="$list" "$list.new" 2>/dev/null || chmod 755 "$list.new"
mv "$list.new" "$list"; sync
