#!/bin/sh
echo "Go1 hardware locked out" >&2; exit 78
# Start the Go1 ROS 2 driver + HTTP API in Docker on this Nano. The robot STANDS UP.
# Usage: sudo sh api_start.sh   (token is read from /home/unitree/go1/api_token)
docker rm -f go1-driver >/dev/null 2>&1
exec docker run -d --name go1-driver --network host --security-opt seccomp=unconfined \
  -e GO1_API_TOKEN="$(cat /home/unitree/go1/api_token)" -v /home/unitree/go1:/host:ro go1-ros2:humble \
  bash -c 'source /opt/ros/humble/setup.bash; python3 /host/api.py & exec /opt/go1/entrypoint.sh'
