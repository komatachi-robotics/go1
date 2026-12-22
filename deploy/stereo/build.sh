#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/melodic/setup.bash
nice -n 10 g++ -pthread -O3 -std=c++14 check.cc $(pkg-config --cflags --libs opencv4) -o check
./check
nice -n 10 g++ -pthread -O3 -std=c++14 direct.cc $(pkg-config --cflags --libs roscpp sensor_msgs gstreamer-app-1.0 opencv4) -o direct.new
mv direct.new direct
nice -n 10 g++ -pthread -O3 -std=c++14 bench.cc $(pkg-config --cflags --libs opencv4) -o bench
