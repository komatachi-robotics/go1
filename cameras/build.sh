#!/bin/bash
# On a camera computer (Jetson Nano, its own OpenCV 4.1): make `eye`.
set -e
cd "$(dirname "$0")"
nice g++ -std=c++14 -O3 -mcpu=cortex-a57 -Wall -Wextra -I/usr/local/include/opencv4 -pthread check.cc -o check
./check
nice g++ -std=c++14 -O3 -mcpu=cortex-a57 -Wall -Wextra -pthread -I/usr/local/include/opencv4 eye.cc -o eye.new -L/usr/local/lib -lopencv_imgcodecs -lopencv_core
mv eye.new eye
