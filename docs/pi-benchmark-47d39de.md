# Go1 Pi deployment and timing, 21 December 2026

Installed the simulation-locked ARM64 release from 47d39de at
`/home/pi/go1/go1-core` and `/home/pi/go1/go1-policy`. The previous binaries
are backed up with execution disabled in `/home/pi/go1-pre-47d39de.wkcVJaq2`.
The copy under `/home/pi/go1/releases/47d39de` includes the checksums,
comparison binaries, depth pipe, passive decoder and fault harness.
The policy weights and both startup lists were unchanged. The terrain
code is available for offline use and has no live sensor feed.

## Timing on the Pi

Cross-compiled with cargo-zigbuild for aarch64-unknown-linux-gnu.2.27,
release profile. Both revisions used the same bench_encode and bench_map
examples from 47d39de. Six rounds alternated which revision ran first on
CPU 2 at a sampled 1.5 GHz. Each value is the median of six batch medians.
The 80 by 80 map benchmark includes recentering at an unchanged origin.
The timing service had a private network and allowed only Unix sockets.

| Workload | c98e0f3 | 47d39de | Speedup |
| --- | ---: | ---: | ---: |
| Encode 614 bytes | 4.113 µs | 1.233 µs | 3.34× |
| Map 64 points | 29.467 µs | 1.887 µs | 15.62× |
| Map 6,400 points | 186.666 µs | 175.903 µs | 1.06× |

The installed policy code had a median step of 1.632 ms across six
1,000-step benchmarks after warmup. The median of the six p99 values
was 1.744 ms and the slowest step was 1.882 ms. The post-install check
gave 1.636 ms median. No policy speedup is attributed to this patch.
The Pi reported throttling flags of zero before and after the benchmark.

## Isolation and checks

The fault and loop tests used private network namespaces with loopback
only. All 25 fault tests passed. The separate 16-second passive run used a
simulated board on CPU 2 and core on CPU 3 with locked memory and FIFO 80.
All 7,996 received frames had zero torque and gains. Three five-second
windows reported 500 Hz, worst wake delays of 21, 24 and 21 µs, and zero
delays over 200 µs in 7,500 ticks. This measures scheduler wake delay
under this workload only. It cannot establish physical response time.

The installed core and policy run and serve modes refused startup without
simulation settings (exit 78). No controller was left running and no live
motion command was sent. The [incident lockout](incident-lockout.md) remains
in effect. The collision cause is unresolved.
