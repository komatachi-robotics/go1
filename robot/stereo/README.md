# Go1 perception diagnostics

The deployed path keeps the stock camera readers. Each Nano runs sync.py
and aligned.py as user units komatachi-clock and komatachi-aligned in
~/go1/front-v1. camera.env supplies ROS_IP and CAMERAS (1 on nano13,
3 4 on nano14, 5 on nano15). The Pi runs komatachi-clouds with
cloud_check.py and the Rust cloud_map worker. Login units were tested
in the current sessions. Cold startup has not been tested.

The launcher supplied truncated offsets. We subtract the argument of
the running reader and apply an expiring Pi clock estimate on copies at
/komatachi/aligned/{face,left,right,rearDown}. This leaves host clocks
and original ROS topics alone. Exposures are not hardware synchronized.
There was no usable chin depth stream.

The Pi publishes /komatachi/terrain/{face,left,right} as separate trunk
frame mono8 grids, 80 by 80 at 4 cm per cell. Zero means unknown.
128 represents body height. The Pi checks freshness before and after
mapping with a 200 ms upper bound. Consumers must expire old maps even
if publication stops. These diagnostics do not control motion.

## Direct front trial

build.sh builds the synthetic check and standalone GStreamer/OpenCV
reader on the Nano. maps.py prepares rectification data. The reader needs
exclusive camera access. Keep it and terrain.service off during normal use.
The original obstacle node depends on the stock front range input.
During interruption /range_front kept publishing a constant value at
50 Hz. Its publication rate cannot prove fresh measurements.

The 20 s standalone trial processed 389 frames. In a steady 9 s window
/komatachi/front/depth_mm (16UC1) ran at 20.16 Hz and the camera-relative
/komatachi/front/grid_cm at 20.15 Hz. Median and p95 receipt ages were
72.7 and 77.4 ms for depth and 82.8 and 89.1 ms for grids. Three pairs
showed median vertical residuals of 0.14–0.16 px at 232 by 200.
No measured targets were available. Metric accuracy and compatibility
with the stock range consumer remain unverified. Earlier attempts using
a rebuilt vendor SDK wrapper failed with heap corruption.

## Offline data

Run python3 robot/stereo/catalog.py ARCHIVE_DIRECTORY with Python 3.9+
to verify the filtered object hashes and regenerate files.csv and
cameras.json. Keep proprietary files and camera images outside Git.
