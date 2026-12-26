# Perception

## What runs now

`cameras/` replaces Unitree's camera programs. One program per camera, `eye`, takes the USB pictures, computes
distance, and sends ground points to `go1d` on the Pi. No ROS and no camera SDK. The sections after this one describe
earlier trials.

Measured on the robot, 2026-12-24, all five cameras at the same time:

| | Unitree | `eye` |
|---|---:|---:|
| Pictures per second | 10 | 19 to 25 |
| Points per picture, front | about 660 | about 2800 |
| Picture to points on the network | | 73 to 107 ms, of that 44 to 67 ms in the camera |
| Chin camera | no points | 20 per second |

- Range 0.2 to 2.5 m. The full 1856 x 800 picture is used, 32 disparities, 9 x 9 blocks, on two cores.
- `make_maps.py` makes one calibration file per camera. It fits the small turn between the two lenses as a rotation.
  The older vertical-only fit left the distance wrong: the cameras disagreed about the height of the floor by up to
  14 cm. The side, chin and belly cameras now agree within 3.5 cm. **The front camera measures the floor about 5 cm too
  low**, so its distances are probably about 15 % too long. A measured target is needed.
- The floor is then set level and to one height for all cameras, with the matcher of `eye` itself. The median height of
  the floor then differs by up to 5 cm between the cameras.
- Wrong matches make small patches. Patches below 200 pixels are dropped. Points on the floor within 0.8 m, before and
  after: chin 92 to 100 %, belly 93 to 100 %, right 81 to 98 %, left 55 to 81 % (real objects stand on the left).
- The map (`go1-terrain`, `ground.rs`) keeps a height and an error for each cell. The error of one look is
  12 mm + 30 mm per m². A height difference is an obstacle only if it is larger than the step limit plus twice its error.
  On a recording in a room with a free floor ahead, false obstacles in the way fell from 263 cells to 19 (0.7 s of pictures) or 36 (8 s).
- Not solved: a few false obstacles still appear on the shiny parquet, one about 0.75 m ahead.

```sh
python cameras/make_maps.py cameras.json pairs/ maps/ --roll R --pitch P    # values of go1-watch
cameras/install.sh on maps/     # now and after each power-on; `state` and `off` also exist
```

**Then level the cameras with the robot itself.** `make_maps.py` knows only that a floor is flat. When the robot stands, its joint
angles say where the floor is. On our robot all five cameras saw the floor 2 to 8 cm too high; after `cameras/level.py` about 1 cm.
Record a short walk on a free flat floor, standing still for 3 s before and 2 s after it:

```bash
sudo python3 points.py 26 points.bin                              # on the Pi: tools/points.py, during the walk
python cameras/level.py points.bin robot.rec SHIFT maps/ level/ corrected.bin
cargo run --release -p go1-nav --example sight -- corrected.bin robot.rec SHIFT   # what the obstacle stop makes of it
```

`robot.rec` is the `GO1_RECORD` of `go1-policy`; SHIFT is when it started on the clock of `points.bin`, in seconds. `sight` replays a
run through the map and the obstacle stop, and prints what was in the way: `GRID=9.1` also prints the map at 9.1 s.

`install.sh on` also stops these Unitree programs after each power-on: `point_cloud_node`, `example_point`,
`mqttControlNode`, `wsaudio`, and on the Pi `node_lcm`, `node_obstacle_*`. **Unitree's obstacle avoidance and app video do not
work then.** Nothing is deleted. `off` and a restart bring everything back.

`go1d` shows the map on its page and at `GET /map`. A click on the map sends the robot there.

## Obstacle stop

Driving by hand (page, `go1ctl move`, API) slows down and stops before steps over 8 cm, walls and edges, also when the
driver still pushes. The speed is always one from which the robot can stop

- before the next obstacle in the direction of travel, and
- going forward, on ground it has seen. The bottom of a trench is never seen, so this also stops before a trench.

Turning is always free. Without pictures the limit is 0.2 m/s. In the dark the pictures
come but show no ground: it does not walk forward. Backward and sideways only obstacles in the map count: what
no camera has seen is not known. Switch it off with the box on the page, `stop=off` or `"obstacle_stop": false`.

`sim/check_stop.py`, driver pushing on: trench and wall, at 0.5 and 1.0 m/s, the body centre stops 0.43 to 0.56 m before
the edge (the nose is 0.34 m ahead of the centre). **Not yet tested on the robot walking.**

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
`deploy/stereo/catalog.py`. Supply 1856 × 800 or native 928 × 400 side-by-side JPEG fit
pairs as camera1.jpg through camera5.jpg. The front fit is required.
The chin fit is optional. The side and rear views used factory geometry.
Never commit calibration data, hardware serials or camera images.

```sh
python3 deploy/stereo/profiles.py "$CATALOG" "$PROFILES" --fit "$FIT" > "$MANIFEST"
python3 deploy/stereo/check_native.py "$PROFILES/camera1.map" --generate "$WORK/plane.jpg"
```

On each Nano use a private directory with the source files in
`deploy/stereo`, the relevant maps and fixtures. Verify the SHA-256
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

Score the returned file locally with `python3 deploy/stereo/check_native.py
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

## Installed camera services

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

### Direct front trial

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

### Offline data

Run python3 deploy/stereo/catalog.py ARCHIVE_DIRECTORY with Python 3.9+
to verify the filtered object hashes and regenerate files.csv and
cameras.json. Keep proprietary files and camera images outside Git.

### Replay v2 results and limits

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

### Standalone five-camera reader

See the measurements at the top of this page.
The new native reader is separate from direct.cc and the installed ROS
camera services. compare_cloud.py compares two Rust workers on identical
live aligned inputs without publishing or sending controller commands.

## Point cloud check

The Pi release
`/home/pi/go1/releases/cloud-check-v3` is an on-demand diagnostic.
It has no startup service and no connection to the policy. The ROS 1
subscriber reads existing front, left and right PointCloud2 topics for
ten seconds. The Rust worker reads only stdin and writes only stdout.
No camera device is opened directly.

The reader expects Unitree's little-endian 32-byte point layout in the
trunk frame. It checks sequence, increasing source timestamps, duplicate
XYZ payloads, and elapsed arrival time separately for each stream.
A stream check requires at least two accepted frames, no rejections,
nonempty maps, and no interarrival or final gap above 500 ms. This is
a diagnostic threshold only. A passing result says nothing about absolute
capture age, depth accuracy or safe stopping distance. In particular,
a repeated cloud can be legitimate in an unchanged scene.

Each input gets an independent 3.2 m square map with 4 cm cells.
The highest point per cell is quantized to centimetres relative to
the trunk. Unknown cells are zero. Points outside the window, below
−1.27 m or above 0.30 m are excluded. There is no gravity correction,
motion compensation, cross-camera fusion or carryover to the next frame.
Treat unobserved areas as unknown. Occupied cells alone cannot establish clearance.

### Observations

Three different JPEG responses came from each of five cameras. Chin
and belly were nearly black. There was no published chin cloud. Belly
produced changing geometry despite the dark image and is excluded.
Source timestamps lagged the Pi by about 252.6 million seconds on the
front camera and 142.5 million on the sides. Absolute capture age and
cross-camera timing cannot be verified.

First ten-second v3 sample on the Pi, with no motion requested.

| Stream | Frames | Hz | Longest gap | Median known cells of 6400 | Median shared cells | p95 absolute height change |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Front | 107 | 10.66 | 120 ms | 109 | 87 | 3 cm |
| Left | 104 | 10.36 | 120 ms | 46 | 33 | 1 cm |
| Right | 106 | 10.56 | 130 ms | 96 | 61 | 7 cm |

Height changes use only cells occupied in both successive accepted
frames. They measure repeatability and include scene changes and
sampling effects. No physical target at a measured distance was available.
An earlier run rejected one front frame before reason counters were added.
The cause of that rejection remains unknown.
Both v3 runs passed with 633 accepted frames combined and no rejections.
The second run measured 3 cm front, 1 cm left and 6 cm right at p95.

### Offline verification

With NumPy installed and CARGO_TARGET_DIR pointing at the external build
directory, run the following from the repository root.

```sh
cargo build --offline --release -p go1-terrain --example cloud_map
python3 tests/test_perception.py
cargo test --offline --workspace
```

A two-frame synthetic Pi replay matched all 12,800 expected cells across
floor, a 10 cm step and lost coverage. This tests map geometry downstream
of stereo reconstruction. It does not validate camera calibration.

## Front stereo replay

This is a recording benchmark. It opens no camera, network or motor
interface. The installed copy at `/home/pi/go1/releases/stereo-replay-v1`
is on demand only. The stock Nano camera process continues to own the
live stereo pair. Its shared-memory preview exposes one eye. This work
does not change live depth frequency.

### Geometry

The front calibration came from the head Nano's
`imageai/mLComSystemFrame/config/cam1_calibFile.yaml`. The two halves
of each 1856×800 recording are calibrated in stored order, then swapped
for positive disparity with upright output. Full-resolution grayscale
decoding and precomputed inverse omnidirectional maps avoid repeated
geometry calculations. Fit a small vertical polynomial once on face_raw
using reversible feature tracks. Measure alignment at 464×400 on separate
api_face and agent_test recordings. On the Pi their median absolute
vertical errors fell from 1.30 to 0.23 px and from 1.20 to 0.14 px.
The sets of accepted tracks vary slightly after alignment.

For the throughput test each eye is rectified to 232×200 with a focal
length of 110 pixels. Block matching in both directions rejects disagreement
greater than one pixel. Nominal axial depth uses the calibration translation
norm interpreted as 24.95 mm. Only values from 0.2–1 m are kept. Zero
means unknown. The Rust worker makes an independent 80×80 camera-relative
height map. This test passes camera-relative coordinates to the grid
without a body transform. There is no motion or gravity compensation.

### Timing

Two held-out JPEGs alternate for 100 measured iterations per condition,
after four warmups. Each output depth array and grid must equal the
corresponding single-threaded reference. Serial and parallel rates
include JPEG decode, rectification, bidirectional matching, depth conversion,
XYZ projection and the Rust map round trip. Parallel runs also compare
the output to the reference. The decoder and matcher use Pi cores 2 and
3 respectively for this isolated benchmark. These are also real-time
control resources. Concurrent control was neither enabled nor tested.

| Input | Serial fps | Pipelined fps | 30 Hz median / p95 latency | Over 33.33 ms |
| --- | ---: | ---: | ---: | ---: |
| Recorded 1856×800 JPEGs | 27.36 | 49.38 | 38.06 / 38.70 ms | 100 of 100 |
| Simulated 928×400 JPEGs | 40.82 | 53.34 | 24.92 / 25.40 ms | 0 of 100 |

Rates use unpaced replay. Latencies are from separate 30 Hz trials,
measured from scheduled arrival to completed map, including queueing.
The second input approximates the configured acquisition resolution
by area resizing and JPEG re-encoding at quality 90 before timing.
Both measurements exclude camera exposure, USB, network transport
and initial calibration. Two recordings cannot establish live accuracy,
dynamic obstacle performance or thermal stability. No measured distance
target was available. A faster implementation still needs real simultaneous
pairs, calibrated distance checks, and synchronized capture timestamps.

### Reproduction

Use Python 3, OpenCV, NumPy, the front calibration, and three local
recordings. No camera images or per-device calibration are in Git.
Use an offline host with an external build directory. On Linux, add
`--cores 2 3` only if those cores are available for this benchmark.

```sh
cargo build --offline --release -p go1-terrain --example cloud_map
python3 tests/test_stereo.py
python3 tools/stereo_replay.py cam1.yaml face_raw.jpg api_face.jpg agent_test.jpg \
  --rounds 100 --pipeline --map-worker "$CARGO_TARGET_DIR/release/examples/cloud_map" --hz 30
```

Omit `--hz 30` for throughput. Add `--half-input` for the synthetic case.
Without `--pipeline`, the tool profiles BM and SGBM at three resolutions
through checked disparity only. The two matching directions run sequentially
inside each frame. A parallel matching trial added overhead without improving
paced latency, so the retained version overlaps decoding with matching only.

The installed replay tool repeated the simulated 30 Hz test with p95
25.43 ms and zero misses in another 100 frames. The subsequent live
cloud check accepted 321 frames across three cameras in ten seconds.
Front, left and right rates were 10.76, 10.76 and 10.46 Hz. Their p95
shared-cell height changes were 4, 1 and 7 cm. Clock skew persists.
