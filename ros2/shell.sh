#!/bin/sh
# Opens a ROS 2 shell next to the running driver (ros2 topic list, teleop_twist_keyboard, ...).
exec docker exec -it go1-driver bash -lc 'source /opt/ros/humble/setup.bash && exec bash'
