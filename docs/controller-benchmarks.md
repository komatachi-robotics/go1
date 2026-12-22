# Go1 simulation benchmarks

## Full-rate regression on the Mac

The policy now checks the simulation lock before loading the model. The
loader bounds file and layer sizes and converts weights directly into half
precision. ARM64 inference shares activation loads across four output rows
while retaining the accumulation order within each row. A comparison with
commit 6ef9a5e on 500 synthetic steps for each of four gaits produced
24,000 bit-identical joint targets. This comparison covers inference given
the same input history. The stance and stopping behavior changed separately.

For the final paired benchmark, run each release binary's `bench` command
ten times in alternating order. Each invocation warms up for 50 steps and
times 1,000. The table shows medians across invocations. Peak resident
memory comes from macOS `/usr/bin/time -l`.

| Metric | 6ef9a5e | Updated |
| --- | ---: | ---: |
| Median step | 110 µs | 66 µs |
| 99th percentile step | 178.5 µs | 90 µs |
| Peak resident memory | 17,040 KiB | 12,272 KiB |

Occasional scheduler stalls remain possible. An earlier development run
included an 18.69 ms step. The policy rejects targets that miss the 20 ms
cycle deadline. It also checks telemetry age before draining the socket
and rejects invalid, replayed or faulted intermediate packets. A software
watchdog cannot guarantee a timely response if the process is suspended.

The simulation runner now defaults to zero velocity. It still stands and
lies down in the simulator. Zero velocity holds a fixed stance. For a
normal transition out of a moving gait, allow 0.6 seconds of active foot
placement before blending to stance over 0.4 seconds. Fault stops bypass
this sequence. Switching directly to a static pose caused a tilt fault at
a 1 m/s request. A separate 100 Hz feedback experiment also triggered a
tilt fault at a 2 m/s request. Both changes were rejected.

With 500 Hz feedback and 50 Hz policy updates, all six final MuJoCo cases
finished without a fault. The stationary excursion was 6.3 mm during the
two-second measurement window. The 20 mm test threshold is a regression
check for this scene. The 2 m/s request achieved 1.52 m/s forward with
0.13 m/s lateral drift. The turning case also translated. Neither result
is suitable for estimating real-world clearance or stopping distance.

## Offline performance checks

Five alternating release benchmark runs on the Mac against c98e0f3,
using the same example harnesses in both builds. Values are medians
of per-run batch medians. Reproduce with Cargo's release profile.

| Workload | Before | After |
| --- | ---: | ---: |
| Full LowCmd encoding | 1185 ns | 249 ns |
| Stationary 80 by 80 map, 64 points | 4683 ns | 170 ns |
| Stationary 80 by 80 map, 6400 points | 17781 ns | 16122 ns |

```sh
cargo run --offline --release -p go1-proto --example bench_encode
cargo run --offline --release -p go1-terrain --example bench_map
```

The checksum tables cost 7 KiB more static storage. Small scans use a
bounded list of 128 cell indices on the stack. The terrain benchmark
includes recentering at an unchanged origin. Neither benchmark measures
Pi timing or full-loop latency. In non-real-time MuJoCo the stationary
run had 9.5 mm excursion and a worst reported wake delay of 6.823 ms.
The 0.3 m/s run averaged 0.28 m/s forward and 0.03 m/s lateral.
