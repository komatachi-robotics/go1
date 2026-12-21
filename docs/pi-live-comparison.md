# Go1 live mapping and isolated Pi comparison, 21 December 2026

The stock readers and obstacle inputs remained live. No physical motion test
was performed. Candidate binaries are staged under ~/go1/replay-v2/candidate
on the Pi. The installed control and policy binaries and startup lists were
left unchanged. The control builds require simulation and loopback.

## Live input

robot/stereo/live_compare.py subscribes to the aligned front cloud and
renders the nearest eligible point on each ray using the front mounting
translation. It uses a 232 by 200 image, 110 px focal length and axial
depth from 200 to 1000 mm. It publishes nothing. Run it from the Pi
replay-v2 directory with ROS Kinetic, NumPy, cloud_check.py and terrain.py
on the import path and OPENBLAS_NUM_THREADS=1. It expects front_map,
../releases/cloud-check-v3/cloud_map and candidate/examples/cloud_map.
Use an external timeout to bound a blocked worker.

All 158 frames in the 15 s three-worker run produced identical nonempty
grids. No input rejects were recorded. Median coverage was 139 pixels
and 78 cells. Timing includes conversion from the rendered depth image
and the worker round trip, excluding rasterization and ROS transport.

| Pi path | Median ms | p95 ms |
| --- | ---: | ---: |
| Original XYZ mapper | 1.544 | 3.278 |
| Revised XYZ mapper | 1.457 | 2.933 |
| Native depth mapper | 0.560 | 1.658 |

Workers ran in fixed order. The small XYZ difference could reflect cache
effects. The comparison only covers sparse filtered returns, with no
physical reference, raw stereo acquisition or evidence of safe clearance.

## Compute and control

The Pi benchmark ran under a transient unprivileged systemd service with
PrivateNetwork and PrivateDevices enabled. Only loopback was present in
/proc/net/dev. The old and candidate policies ran on CPU 2 in order A B
B A A B. Each run included 50 warmup steps and 1000 timed steps on fixed
sensor input. Values below are medians of the three runs per binary.

| Policy step | Installed | Candidate |
| --- | ---: | ---: |
| Median | 1646 µs | 1257 µs |
| p99 | 1815 µs | 1540 µs |

Streaming history alone gave no reliable gain. Packing ARM64 weights
in four-row blocks reduced median step time by 24%. The model, control
limits and reduction order are unchanged. A slower alternative to modulo
indexing was discarded. Terrain insertion stayed near 1.88 µs for 64
points and 176 µs for 6400 points. Grid serialization now walks contiguous
row segments. The installed uncached packet encoder took 1.232 µs median.

Both isolated 16 s control tests used a fake board on CPU 2, the passive
loop on CPU 3, locked memory and FIFO 80. Each produced 8001 frames with
zero torque and gains. All three full five-second intervals per run
reported 500 Hz and zero delays over 200 µs. Worst wake delays were 27 µs
installed and 32 µs candidate. Caching exact passive and brake packets
avoids repeated encoding. No scheduling gain was established. The Pi
passed 17 candidate Rust tests and 25 fault tests. Throttling flags were
zero before and after the checks.

The front Nano's wsaudio main thread averaged about 98% of one core
since launch, with no connected clients observed at inspection. The
audio listener was left running to preserve functionality. A point-in-time
observation cannot establish whether the audio service is needed later.
