#!/bin/sh
# Starts the Go1 ROS 2 driver in the background.
# WARNING: the robot STANDS UP at start. stop-driver.sh makes it LIE DOWN and turns the motors off.
docker rm -f go1-driver >/dev/null 2>&1
exec docker run -d --init --name go1-driver go1-ros2:humble
