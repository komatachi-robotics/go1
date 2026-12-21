#!/bin/bash
# Add only the pinned diagnostic observer. No upgrade or replacement of installed services.
set -euo pipefail
umask 077
test "$(id -un)" = pi
test -f "$HOME/go1/front-v1/cloud_maps.py"
test "$(cat /sys/class/hwmon/*/in0_lcrit_alarm)" = 0
systemctl --user is-active --quiet komatachi-health
unit=komatachi-pack-watch.service
base="$HOME/go1/pack-watch-v1"
dest="$HOME/.config/systemd/user/$unit"
stage=$(mktemp -d "$XDG_RUNTIME_DIR/pack-watch.XXXXXXXX")
trap 'rm -rf -- "$stage"' EXIT
cd "$stage"
tar -mxf - power.py watchdog.py "$unit" SHA256SUMS
sha256sum --quiet -c SHA256SUMS
sha256sum --quiet -c - <<'HASHES'
c5110385d8e18e1ee36da050def64537de7708be1c18b686a4993e953a0d5f03  power.py
c23337f0e6c5d7d599f695d775b6ed72f307d6f675e3cbf2ac9ea469e8388428  watchdog.py
967752fa1ed678788e363bc68b95cf5055794e37a7edfcc72c8cad0e11fe34e0  komatachi-pack-watch.service
HASHES
systemd-analyze --user verify "$stage/$unit"
if test -L "$base" || test -L "$dest"; then exit 1; fi
if test -d "$base"; then
    for name in power.py watchdog.py "$unit" SHA256SUMS; do
        test ! -L "$base/$name"
        cmp "$name" "$base/$name"
    done
else
    tmp=$(mktemp -d "$HOME/go1/.pack-watch.XXXXXXXX")
    trap 'rm -rf -- "$stage" "$tmp"' EXIT
    cp power.py watchdog.py "$unit" SHA256SUMS "$tmp/"
    (cd "$tmp" && sha256sum --quiet -c SHA256SUMS)
    sync -f "$tmp"
    mv -T "$tmp" "$base"
fi
if ! test -e "$dest"; then
    ln "$base/$unit" "$dest"
fi
cmp "$dest" "$unit"
sync -f "$base"
systemctl --user daemon-reload
systemctl --user enable --now "$unit"
sync -f "$dest"
sleep 2
systemctl --user is-enabled "$unit"
systemctl --user is-active "$unit"
test "$(systemctl --user show -p FragmentPath --value "$unit")" = "$dest"
cat "$XDG_RUNTIME_DIR/komatachi-pack-watch.json"
echo
