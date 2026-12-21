# Front stereo replay on the Go1, 21 December 2026

This is a recording benchmark. It opens no camera, network or motor
interface. The installed copy at `/home/pi/go1/releases/stereo-replay-v1`
is on demand only. The stock Nano camera process continues to own the
live stereo pair. Its shared-memory preview exposes one eye. This work
does not change live depth frequency or the [lockout](incident-lockout.md).

## Geometry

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

## Timing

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

## Reproduction

Use Python 3, OpenCV, NumPy, the front calibration, and three local
recordings. No camera images or per-device calibration are in Git.
Use an offline host with an external build directory. On Linux, add
`--cores 2 3` only if those cores are available for this benchmark.

```sh
cargo build --offline --release -p go1-terrain --example cloud_map
python3 tools/test_stereo.py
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
