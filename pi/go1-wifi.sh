#!/bin/sh
# Go1 Wi-Fi client: Unitree's configNetwork.sh forces wlan0 down at every boot.
# Wait until it has finished (hostapd is up), then bring wlan0 up so wpa_supplicant joins the home Wi-Fi.
for i in $(seq 1 120); do pgrep -x hostapd >/dev/null && break; sleep 1; done
sleep 8
ip link set wlan0 up
wpa_cli -i wlan0 reconfigure >/dev/null 2>&1
exit 0
