# Go1 startup collision, 21 December 2026

**No physical testing. Keep power off.** This software change applies to new
builds from this checkout. It cannot inhibit a separate controller, an old
binary, another client, a forwarded localhost port or the robot at boot.

## Simulation safeguards

Both Rust layers require at least 30% reported charge before starting
and stop at 25% or below while active. These are simulation settings
based on the maintenance thresholds. The core also requires six
plausible cell readings and checks repeated board ticks for faults.
Fault 13 latches on a reserve violation at activation or a low or
incomplete pack during motion. The existing invalid-state check handles
zero and out-of-range charge. A stale, faulted or incomplete reading
sets the core protocol SOC byte to zero, which the policy rejects.
Passive diagnostics can still report low pack readings.

After the simulation challenge, any supervisor byte or closed input
revokes permission. The software stop tests exercise loopback only.
They cannot validate the independent emergency stop or motor isolation.

## Evidence and uncertainty

After a reboot, the first responses were uninitialized. Around 52 seconds
of Pi uptime the stock controller reported mode 6. At 56 and 62 seconds it
reported mode 2. At 62 seconds the reported horizontal velocity was about
+0.50 and −0.38 m/s. At 112 seconds it reported mode 7. These were samples,
not a continuous trace. The operator reported a collision with a sofa.

The Mac sent high-level IDLE datagrams for telemetry. It continued polling
during the transition. No stand or walk request from this test is recorded.
The SDK used by the old reader also assumes 32-byte motor records where
HighState uses 38. The corrected decoder does not resolve causation.

The pre-incident backup has sportMode and triggerSport in the Pi launch list.
The sport keeper checks every 200 ms and can restart Legged_sport. The
triggerSport executable references the high-level SDK send functions.
This establishes a possible command path. There is no packet trace identifying
the initiating sender. Preserve startup logs and any captures from unpowered
storage before another boot rotates them. Check for remote, ROS, app and
other clients as well as startup actions.

## Offline controls

Run from the repository root with CARGO_TARGET_DIR pointing to the external
build volume. Use an isolated host without forwarding to hardware.

```sh
cargo build --offline --workspace
cargo test --offline --workspace
python3 tools/test_lockout.py
python3 tools/passive_state.py < recording.pcap
```

The packet reader consumes classic untagged Ethernet IPv4 UDP captures on
stdin. It has no socket or polling fallback. It decodes supported packets
from the Pi or motor board, including separate motor strides. It cannot
check authenticity, freshness or physical plausibility. A quiet link may
have no state packets. Never infer stopped motors from missing telemetry.

The candidate pi/startlist.review-only comments out every word recognized
in the archived list. The archived update.sh treats each whitespace-delimited
word separately and skips words beginning with #. The candidate also disables
network configuration and obstacle services. It is an offline review fixture,
not an installer. It cannot account for another launcher, firmware, automatic
updates or a different current list. Do not copy it to a live robot.
A delayed kill script cannot prevent the first motion.

## Conditions before reconsidering hardware

1. Have the manufacturer or a qualified robotics technician inspect the
   collision damage, actual startup chain and joint initialization. Review
   current storage offline. Confirm that loss of a controller or its restart
   cannot enable motion without deliberate local arming.
2. Provide an independently operated, manufacturer-approved emergency stop
   and restraint appropriate to this Go1. Verify stopping and prevention of
   automatic restart independently of the network and application. A stop
   endpoint, damping sample or SSH kill cannot establish this.
3. Require a supervised, restrained commissioning procedure that also
   respects the [Go1 startup pose](https://docs.trossenrobotics.com/unitree_go1_docs/getting_started/basic_usage.html).
   Do not assume hanging legs give valid joint zeroes. Resolve the fixture
   and startup sequence with the technician before energizing.
4. Verify startup, loss of communications, stale or invalid state, competing
   clients and restart behavior under that procedure. Record independent
   observations. Keep the floor test blocked until those results are reviewed.

No hardware release or automatic rearming mechanism is provided here.

## Follow-up audit of the December 20 archives

The primary Pi sport log records a connection from the Mac on port 8090,
disconnection, then a Pi-local client on 8091 followed by an SDK trigger.
The triggerSport log identifies its local port as 8091. The first recorded
mode 6 and 2 commands appear later, after a new client connection. Mode 2
also appears with zero velocity. These events predate the collision.
They distinguish enabling the SDK from requesting locomotion. They do
not identify the incident sender or establish which commands were accepted.

The primary and backup Pi trees both list sportMode and triggerSport.
The three Nano startup lists include camera and person-tracking software.
A list is incomplete evidence of what actually ran. The present boot media
and collision-day logs were unavailable. Preserve the Pi's .startlog,
.startlog_bak, sportMode/log and triggerSport/log before another boot,
along with existing packet captures, service logs and boot configuration.
Review a read-only copy with a qualified technician. No installation or
power cycle is part of this audit.

The following commands read offline files. No archive member is executed.

```sh
python3 tools/audit_boot.py /path/to/backup/*.tar.gz
python3 tools/check_boot_review.py /path/to/backup/pi.tar.gz
python3 tools/passive_state.py --audit < recording.pcap
```

The review check compares both archived launch lists to the candidate,
which selects zero applications under the observed word-splitting rule.
It cannot prove that the candidate works on current storage. The packet
audit reports the observed source address and port for recognizable
commands. It includes IDLE and flags invalid startup samples. Source
addresses do not establish operator identity. Packets sent locally on
the Pi may be absent from an Ethernet capture.

## Simulation interlocks

The simulation harness answers one process-specific challenge on the
core's standard input and holds the pipe open. The challenge prevents
reuse across restarts. It is neither authentication nor human approval.
The core requires 250 ms of fresh simulated state in the folded fixture
pose and a first target within five seconds of qualification. The pose
envelope is specific to MuJoCo. It cannot certify real encoder alignment.

A second client, malformed target, sequence discontinuity, invalid state,
supervisor loss, stop packet or timeout latches a fault. A new valid packet
cannot clear it. A duplicate board tick does not refresh the 50 ms state
watchdog. Target timeout is 100 ms. The policy server requires a passive
first command and a separate stand request, and stops on a 300 ms command
timeout. Its stop packet shares the same CPU and transport as other
commands. If the core itself stalls it can only react after it runs again.
Damping commands do not guarantee that the robot will stop or stay upright.

Run the additional checks on the isolated simulation host after the debug
build described above.

```sh
cargo build --offline --release -p go1-core -p go1-policy
python3 tools/test_faults.py -v
bash tools/sim_test.sh 'vx=0.2 secs=3'
```

Set PY to the MuJoCo Python interpreter and MENAGERIE to the unitree_go1
model directory. The fault tests use a fake board on loopback. The pose
tests substitute the recorded joint angles into synthetic telemetry.
None of these checks exercise the stock firmware or actual actuators.

## Full-rate regression on the Mac

The hardware lockout remains in force. The physical controller and current
Pi startup configuration were unavailable. All results below are local.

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

## Collision log recovered on the next boot

This supersedes the earlier availability notes. A read-only SSH copy at
24 seconds of uptime preserved the preceding sportMode/log, triggerSport/log,
.startlog_bak, active start list, update script and keeper before the new
sport process opened its log. The current .startlog was missing then.
The raw files are held locally outside Git. No high-level or joint-level
requests were used on this boot.

The preceding sport log records the Mac client on 8090 disconnecting,
then the Pi client on 8091 connecting immediately before SDK activation.
A local 8084 connection and another Mac connection and disconnection
follow. The controller specifically attributes its transition to trotting
to a small margin. The next line reports unavailable obstacle range data.
Later it reports an overheat-related switch to damping. The log does not
specify which component, measured temperature, or whether the detection
was correct. Do not equate this with a confirmed battery fault.

No mode request or velocity command is identified in that log. The event
order supports a controller-initiated balance response as a hypothesis.
It does not explain the underlying margin condition or exclude other inputs.

On the subsequent boot the Pi independently triggered the SDK at about
42 seconds with no Mac control traffic. At 61 seconds appTransit owned
8083 and 8084, connected to the stock controller's 8082 and 8010.
Socket ownership on this boot cannot identify the contents of prior
packets. No trotting transition was recorded in the samples through 61
seconds. That is not proof of physical rest.

The live primary startup list still includes sportMode, triggerSport,
appTransit and utrack. No startup or motor configuration was changed.
Retain the hardware lockout. Include the thermal event, collision damage,
startup stance, balance state and missing range data in the service review.

## Future-boot containment applied on the Pi

After the operator reported standing on the subsequent boot, both Pi
start lists were backed up, atomically replaced and independently read
back over SSH. Each now selects only roscore, configNetwork and 07obstacle.
The last entry launches LCM and obstacle processing, including traversal
and avoidance nodes. It is not a verified motor isolation mechanism.
The earlier empty review fixture is separate from these live lists.

Neither list selects sportMode (which launches the keeper), triggerSport,
appTransit or utrack. Programming, the tunnel, dependency updates and the
web monitor are also absent. Stock remote and app behavior may be unavailable
after restart. No controller was killed and no reboot was issued. The change
only affects later processing of these lists. No motor command or state
probe was used. The existing session remains capable of motion.

The originals are in /home/pi/go1-before-boot-lockout-kgitj5uc and were
copied to the external evidence directory outside Git with the replacements.
Both original hashes matched the pre-edit files. No powered startup test
was performed. Treat physical motor inhibition as unverified. Keep the
hardware lockout and all commissioning conditions in force.

## Observations after the next startup

Both saved startup lists matched the containment copies. At 66 seconds
of uptime the Pi showed ROS and obstacle nodes, no sport controller or
keeper, and no matching motion sockets. At about 155 seconds the sport
process check was still negative. An eight-second passive sample on eth0
and loopback found zero matching IPv4 UDP packets with the protocol header
on ports 8007 or 8082. The sample cannot establish posture, temperature,
battery charge or motor inhibition. No state request was sent.

For the incident archive rooted inside the autostart directory, run
`python3 tools/audit_boot.py --autostart-root pi-boot.tar`. The sport log
records the Pi port 8091 connection, SDK trigger, a transition to trotting
attributed by the controller to insufficient margin, missing obstacle
range data and later thermal damping. The log does not identify a causal
command. The duplicate-tick fault found in the separate Rust simulator
is not evidence that this code was controlling the robot at the time.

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
