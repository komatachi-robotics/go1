#!/bin/bash
# On a camera computer, before each start of eye: wake camera $1 if it gave no picture.
#   wake.sh NUMBER          before the start
#   wake.sh NUMBER failed   after a failure: wake it at the next start
# After power-on the cameras send nothing until Unitree's point_cloud_node has used them once. What it sets is not known yet, so it
# runs here for some seconds. It needs the ROS master on the Raspberry Pi; if that is not there yet, the next start tries again.
n=$1; failed=/dev/shm/eye$n.failed; seen=/dev/shm/eye$n.started
if [ "$2" = failed ]; then [ "$SERVICE_RESULT" = success ] || touch "$failed"; exit 0; fi
[ -f "$failed" ] || [ ! -f "$seen" ] || exit 0
touch "$seen"; rm -f "$failed"
cd ~/Unitree/autostart/camerarosnode/cameraRosNode || exit 0
# Lines "device camera", written by Unitree's gencamparams: the first device uses the first configuration.
line=$(grep -n " $n\$" patch | cut -d: -f1)
case $line in 1) file=stereo_camera_config.yaml;; 2) file=stereo_camera_config1.yaml;; *) echo "camera $n is not in $PWD/patch"; exit 0;; esac
export ROS_MASTER_URI=http://192.168.123.161:11311 ROS_IP=$(hostname -I | tr ' ' '\n' | grep -m1 '^192\.168\.123\.')
source ./devel/setup.bash
timeout -k 2 12 ./devel/lib/unitree_camera/point_cloud_node "_run_config_file:=./src/unitree_camera/config/$file" "camera$n" 0 "__name:=wake$n" > /dev/null 2>&1
echo "camera $n woken"
