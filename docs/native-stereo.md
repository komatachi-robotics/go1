# Go1 camera and terrain performance

## What changed on the robot

The Pi runs the optimized Rust `cloud_map` diagnostic worker. It takes
independent trunk-frame XYZ scans, excludes out-of-range points and
keeps the highest encoded return in each cell. The projection is fixed
at 80 × 80 cells and 4 cm spacing. Identity pose and monotone encoding
allow one pass without a second point array or a moving fusion grid.
The general odometry-aware `HeightMap` is unchanged.

The three Nano builds of the standalone camera reader were staged in
temporary storage. All devices were queried read-only. The existing camera
processes still own them. The new reader has no motor, network, ROS or
Unitree SDK dependency. It uses Linux V4L2, OpenCV for image decoding
and calibration map conversion, and ARM NEON for stereo. It depends on
private per-camera calibration and the existing Jetson OS and drivers.
It does not replace the board firmware, battery electronics, audio,
stock obstacle logic or motion services.

## Measured comparisons

The Pi compared workers on each incoming aligned frame, alternating order
per camera. Timings include pipe round trips and exclude ROS reception
and preparation of the same XYZ bytes for both workers. Every grid matched.

| Live view | Frames | Old median / p95 ms | New median / p95 ms |
|---|---:|---:|---:|
| Face | 156 | 0.326 / 0.406 | 0.147 / 0.210 |
| Left | 161 | 0.309 / 0.613 | 0.155 / 0.494 |
| Right | 156 | 0.299 / 0.368 | 0.137 / 0.195 |

After installation the 28-second sample contained 291 face, 303 left
and 290 right maps with no sequence gaps. The longest interval was
169 ms. The camera publishers still determine the update rate.

The Nano benchmark alternated execution order, warmed each path six
times and timed 60 JPEG-to-depth calls per implementation per board.
It used one CPU thread per path. Input bytes were in memory. USB,
exposure, transport and ROS latency are excluded.

| Nano | Input | OpenCV median / p95 ms | Optimized median / p95 ms |
|---|---|---:|---:|
| 13 | Three recorded face pairs | 19.22 / 27.33 | 10.54 / 14.62 |
| 14 | Synthetic left pair | 18.47 / 23.38 | 11.00 / 17.73 |
| 15 | Synthetic rear pair | 18.47 / 18.95 | 11.10 / 11.63 |

The fixed matcher uses clipped horizontal gradients, 16 disparity
candidates, sliding 9 × 9 costs and a reverse check only at selected
correspondences. It preserves the reference's subpixel rounding,
uniqueness and texture checks. See the [OpenCV 4.1.1 reference](https://github.com/opencv/opencv/blob/4.1.1/modules/calib3d/src/stereobm.cpp).
The sampling table caches the source offset and fractional coordinates
for each pixel. This implementation targets 232 × 200 with a 110-pixel
focal length and 200–1000 mm depth range. Zero means unknown.

Each board matched the reference on 64 synthetic stereo cases and its
benchmark images. All three archived front frames matched the saved
depth bytes after restoring the front alignment correction. The five
synthetic plane checks placed 98.3–99.5% of central pixels within 10 mm
of the generated depth. This tests internal geometry consistency only.
The Pi and Mac produced identical camera-relative Rust grids from all
eight replay frames. Physical accuracy, exposure synchronization,
occlusions in motion and live capture with this new binary remain unverified.

## Reproduction

Build profiles locally using the verified private catalog from
`robot/stereo/catalog.py`. Supply full 1856 × 800 side-by-side JPEG fit
pairs as camera1.jpg through camera5.jpg. The front fit is required.
The four other views used factory geometry only for these checks.
Never commit calibration data, hardware serials or camera images.

```sh
python3 robot/stereo/profiles.py "$CATALOG" "$PROFILES" --fit "$FIT" > "$MANIFEST"
python3 robot/stereo/check_native.py "$PROFILES/camera1.map" --generate "$WORK/plane.jpg"
```

On each Nano use a private directory with the source files in
`robot/stereo`, the relevant maps and fixtures. Verify the SHA-256
manifest for the maps being tested. The observed port assignment is
specific to this robot. USB identifiers are shared. Physically swapping
cameras or cables requires a new inventory and calibration check.

| ID | View | Nano | USB port |
|---|---|---|---|
| 1 | Face | 13 | 3.2 |
| 2 | Chin | 13 | 3.1 |
| 3 | Left | 14 | 3.2 |
| 4 | Right | 14 | 2 |
| 5 | Rear down | 15 | 3 |

Example for Nano13 on ARM64 Linux with OpenCV 4.1 in /usr/local.

```sh
bash build_native.sh
./native --probe 1 camera1.map
./native --replay 1 camera1.map < plane.jpg > plane.depth
./compare 1 camera1.map pair-30.jpg pair-150.jpg pair-300.jpg
```

Score the returned file locally with `python3 robot/stereo/check_native.py
"$PROFILES/camera1.map" --score "$WORK/plane.depth"`. Each output record
contains 92,800 bytes of little-endian camera-relative axial depth.
The optional ten-second trial requires exclusive camera access.
It checks monotonic timestamps and drops frames older than 150 ms.
Its raw output has no timestamps or transforms. Keep it disconnected
from obstacle and motion inputs. No process takeover or startup change
is part of this test.
