#!/bin/sh
# Start (or restart) the Go1 camera agent for the face camera on this Nano.
pkill -f "python3 .*go1_camera_agent.py" 2>/dev/null
sleep 1
setsid nohup python3 /home/unitree/go1_camera_agent.py face /dev/video1 8780 >/tmp/go1_cam.log 2>&1 < /dev/null &
