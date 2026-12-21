# Go1 camera and terrain performance

## What changed on the robot

The Pi runs the optimized Rust `cloud_map` diagnostic worker. It takes
independent trunk-frame XYZ scans, excludes out-of-range points and
keeps the highest encoded return in each cell. The projection is fixed
at 80 × 80 cells and 4 cm spacing. Identity pose and monotone encoding
allow one pass without a second point array or a moving fusion grid.
The general odometry-aware `HeightMap` is unchanged.

The three Nano builds of the standalone camera reader were staged in
temporary storage. Only the chin camera was temporarily taken over for live tests.
The original readers own all five cameras again. The new reader has no motor, network, ROS or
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
occlusions in motion and live capture on the other four cameras remain unverified.

## Live chin commissioning on Nano 13

Two ten-second runs of our direct reader in the same scene gave these
results. The second used a vertical correction fitted on the first
run's sample 30, so both exposure and geometry changed.

| Setting | Frames including startup | Steady FPS | Timestamp to depth median / p95 ms | Median nonzero depth |
|---|---:|---:|---:|---:|
| Auto, factory geometry | 192 | 21.40 | 59.35 / 69.21 | 53.65% |
| Fixed, fitted geometry | 269 | 29.99 | 43.78 / 52.15 | 52.25% |

Each run discarded one initial buffer and then had contiguous sequences.
The fixed run averaged 26.9 FPS including startup. Its maximum gap after
startup was 36.05 ms. Median / p95 computation took 10.88 / 19.48 ms.
Age starts at the V4L2 monotonic timestamp and ends before transport.
On the held-out auto sample 120, median absolute vertical correspondence
error fell from 0.78 to 0.22 output pixels. With the fitted profile,
the two auto samples had 55–56% coverage and the three fixed samples
52–53%. Coverage alone cannot establish distance accuracy.

Alternating replay of the three fixed samples gave median JPEG-to-depth
times of 17.89 ms for OpenCV and 9.80 ms for NEON. Depth matched exactly
on these pairs and 64 synthetic cases. The three camera-relative Rust
grids matched byte for byte between Pi and Mac.

For each live test a separate temporary supervisor restored the original
chin executable. It now runs under a transient user unit until reboot.
We checked shared-memory updates, restored exposure controls and unchanged
front reader PID. No boot changes were made. A permanent switch still
needs compatible output, stale-frame handling, measured targets and
validation across lighting conditions. Keep the obstacle readers in place.

## Reproduction

Build profiles locally using the verified private catalog from
`robot/stereo/catalog.py`. Supply 1856 × 800 or native 928 × 400 side-by-side JPEG fit
pairs as camera1.jpg through camera5.jpg. The front fit is required.
The chin fit is optional. The side and rear views used factory geometry.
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

For an already idle chin sensor on this particular Nano, use an empty
private directory (mode 0700). The helper requires automatic exposure
at entry, selects UVC exposure 7200 and gain 255 for this scene, and
attempts restoration on exit including capture errors. It cannot
recover from a hard kill or power loss. It never stops a reader.
The measurement writes up to three private JPEG pairs and a CSV.
Keep them outside the checkout. Run the report on the host with NumPy.

```sh
python3 "$SOURCE/chin_measure.py" "$BIN/native" "$PROFILES/camera2.map" > capture.csv 2> run.log
python3 "$SOURCE/report_chin.py" < capture.csv
```

Check run.log for startup drops and restoration errors. The report
counts gaps only between accepted frames.

## Timestamped diagnostic pipe

The opt-in ten-second mode is `native --timed ID cameraN.map CLOCK`
on an idle, identified camera. CLOCK is the Nano front-v1 clock file
from sync.py. Use `native --clock CLOCK` to test the time conversion
without opening any camera. A missing, malformed or older than 23 s
offset, a clock sampling interval over 1 ms, a correction step above
5 ms or a non-advancing translated time stops output. The 23 s limit
assumes sync.py writes its expiry as sample time plus 70 s.
No system clock is adjusted. This estimates capture time in Pi wall
time from the V4L2 monotonic timestamp. It cannot synchronize exposure
triggers or determine the sensor's internal delay.

Each frame has a 32-byte little-endian header (`<4sIIIqq`) with magic
KTD1, camera ID, sequence, byte count, Nano monotonic capture microseconds
and Pi epoch microseconds followed by 92,800 bytes of axial depth.
Use `python3 -B timed_depth.py ID` on the Pi to check the receiving
camera and time sequence before extracting raw depth for diagnostics.
It rejects data over 200 ms old or more than 5 ms ahead. It does not
publish, actuate or enforce freshness downstream. No output must be
treated as missing data. Raw consumers cannot ingest the header.

All three Nanos passed clock conversion tests and produced identical
native executable hashes. Replay of one fixture per port matched the
previous depth output. A transport test used replay depth and separately
generated current timestamps for each of the five IDs. The Pi accepted
all five records. This did not test a live timed camera takeover.
