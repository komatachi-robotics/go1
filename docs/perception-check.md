# Go1 perception diagnostic, 21 December 2026

Keep the [motion lockout](incident-lockout.md) in place. The Pi release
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

## Observations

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

## Offline verification

With NumPy installed and CARGO_TARGET_DIR pointing at the external build
directory, run the following from the repository root.

```sh
cargo build --offline --release -p go1-terrain --example cloud_map
python3 tools/test_perception.py
cargo test --offline --workspace
```

A two-frame synthetic Pi replay matched all 12,800 expected cells across
floor, a 10 cm step and lost coverage. This tests map geometry downstream
of stereo reconstruction. It does not validate camera calibration.
