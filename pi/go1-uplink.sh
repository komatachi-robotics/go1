#!/bin/sh
# Go1 uplink: a second (macvlan) interface on eth0 that takes a DHCP address from the
# LAN the robot's Ethernet port is cabled to. eth0 keeps 192.168.123.161 untouched.
modprobe macvlan 2>/dev/null
ip link show lan0 >/dev/null 2>&1 || ip link add link eth0 name lan0 address 02:60:01:85:b6:2c type macvlan mode bridge
ip link set lan0 up
# dhcpcd configures lan0 by itself; wait for a lease, then prefer its gateway over the dummy eth0 default.
for i in $(seq 1 30); do
  GW=$(ip -4 route show dev lan0 default | awk '{print $3; exit}')
  [ -n "$GW" ] && break
  sleep 1
done
[ -n "$GW" ] && ip route replace default via "$GW" dev lan0 metric 50
exit 0
