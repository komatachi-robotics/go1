# Go1 startup collision, 21 December 2026

**No physical testing. Keep power off.** This software change applies to new
builds from this checkout. It cannot inhibit a separate controller, an old
binary, another client, a forwarded localhost port or the robot at boot.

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
