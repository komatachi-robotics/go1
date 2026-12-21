#!/bin/bash
echo "Go1 hardware locked out" >&2; exit 78
# Starts the CRC relay, then the Go1 driver against it. SIGINT -> driver lies the robot down and disables motors.
source /opt/ros/humble/setup.bash
/opt/go1/go1-relay 127.0.0.1:8082 "${ROBOT_IP:-192.168.123.161}:8082" &
sleep 0.5
exec /opt/ros/humble/lib/unitree_ros/unitree_driver --ros-args \
  --params-file /opt/ros/humble/share/unitree_ros/config/params.yaml -p robot_ip:=127.0.0.1
