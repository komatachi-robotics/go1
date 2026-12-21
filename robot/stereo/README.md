# Go1 perception diagnostics

The deployed path keeps the stock camera readers. Each Nano runs sync.py
and aligned.py as user units komatachi-clock and komatachi-aligned in
~/go1/front-v1. camera.env supplies ROS_IP and CAMERAS (1 on nano13,
3 4 on nano14, 5 on nano15). The Pi runs komatachi-clouds with
cloud_check.py and the Rust cloud_map worker. After a power cycle the Pi mapper retried once after ROS time initialization
failed. Nano alignment units retried twice each. All recovered automatically.
A six-second sample showed 9.96–10.25 Hz with no output sequence gaps
on the three grids.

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

## Replay v2 results and limits

The v2 staging directory is ~/go1/replay-v2, separate from the active
services. No autostart changes. The Pi terrain.py now requires the
front_map binary from crates/go1-terrain/examples and cannot use the
old cloud_map protocol. The active cloud_maps.py still uses cloud_map.
Build both with cargo build --release -p go1-terrain --examples.

On the Pi, bench_map.py compared validation, projection, pipe transfer
and grid generation over three saved frames with 90 timed requests per
run after six warmups. The old path took 5.93 and 5.84 ms median versus
0.86 and 0.78 ms with front_map. The p95s were 8.25 and 7.71 ms versus
1.53 and 1.36 ms. Every output byte matched. These are replay times
without camera, ROS or network delay. Run bench_map.py with the paths
to cloud_map, front_map and raw 92800-byte depth files in that order.
test_pipeline.py exercises 60 randomized frames and malformed input.

The Nano bench program reads local JPEGs only. Run bash build.sh then
./bench pair-*.jpg in a directory with maps.bin and the recorded pairs.
A two-worker prototype reproduced the baseline depth hashes but had
variable tail latency. The final implementation uses one thread, cached
depth conversion, mapped JPEG input and reused buffers. After power loss, the Pi and Nano staging directories contained
empty files. We restored the affected files, flushed writes, verified
SHA-256 hashes and rebuilt on nano13. Synthetic checks passed and all
three standard depth frames matched both the old reader and archived
outputs byte for byte. Two 60-frame replay runs measured 22.04 and
20.07 ms median JPEG-to-depth time with p95 of 37.63 and 34.00 ms.
Both p95s exceeded the 33.33 ms frame interval at 30 Hz. The second
Pi comparison took 0.85–0.87 ms median versus 5.71–5.74 ms with the
old mapper, with identical grids. The new capture path was not exercised
on live hardware during this recovery.

Use direct --replay with a side-by-side JPEG on stdin to produce raw
LE16 axial depth on stdout. The offline-only --replay-near mode widens
the search to 64 disparities and accepts 50–1000 mm. It reduces overlap
near image borders and can introduce false matches. The standard path
still rejects values below 200 mm. Do not feed near replay into front_map.

range_audit.py subscribes to stock filtered clouds and ranges with
cloud_check.py on the Python path. Matching by source timestamp gave
62 front, 64 left and 62 right pairs with zero maximum absolute difference
in six seconds. The stock calculation subtracts its range origin from
the closest eligible point after filtering. Its nominal empty-cloud
fallback is deliberately treated as unknown. All observed values were
under 200 mm. This comparison checks the final arithmetic only. It
does not reproduce the vendor outlier filter, verify distance, guarantee
freshness or establish compatibility with the downstream obstacle node.

For a recorded fronto-parallel target with independently measured axial
distance, run depth_audit.py with --target-mm DISTANCE --roi X Y W H
and one or more raw depth frames. Select a patch fully inside the target.
Review coverage alongside median signed bias and p95 absolute error.
A missing or invalid return cannot establish free space. No reference
measurement was available for the archived pairs.

## Standalone five-camera reader

See [builds, calibration, replay tests and measurements](../../docs/native-stereo.md).
The new native reader is separate from direct.cc and the installed ROS
camera services. compare_cloud.py compares two Rust workers on identical
live aligned inputs without publishing or sending controller commands.
