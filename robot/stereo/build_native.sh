#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
flags=(-std=c++14 -O3 -mcpu=cortex-a57 -Wall -Wextra -I/usr/local/include/opencv4 -L/usr/local/lib
       -lopencv_calib3d -lopencv_imgcodecs -lopencv_imgproc -lopencv_core)
nice -n 10 g++ check.cc "${flags[@]}" -o check
./check
nice -n 10 g++ native.cc "${flags[@]}" -o native.new
nice -n 10 g++ compare_bm.cc "${flags[@]}" -o compare.new
mv compare.new compare
mv native.new native
