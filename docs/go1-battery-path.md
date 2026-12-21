# Go1 Pro battery telemetry investigation

## Findings on this robot

The prior session recorded 27%, 55% and 42% at different times. Both
the high-level and low-level readers transmitted packets on the robot
control interfaces before receiving state. Those are historical readings.
They tell us this robot has supplied charge data in the past. They do
not establish which pack is installed now or its current charge.

The Pi's appTransit 1.5.0 executable and archived copy had the same
SHA-256 digest, efd052b8fabe65e7d327f117f5a3c09a451da27332b2d8cbe5a10a27c1f02f88.
Inspection of the local ARM64 executable without starting it showed that
Custom::RobotControl receives HighState, copies 34 bytes beginning at
offset 835 into a separate buffer and supplies that buffer to the
bms/state MQTT publication. The archived webMonitor reads SOC at byte
3 of the payload, matching byte 838 in the historical high-level
reader. The same executable handles control commands and transmits UDP.
The bridge and sport controller remain disabled after the collision.

## Independent cross-checks

- The [Go1 SDK state definitions](https://github.com/unitreerobotics/unitree_legged_sdk/blob/go1/include/unitree_legged_sdk/comm.h)
  include BmsState in HighState and LowState. BmsCmd.off is a pack
  power-off request. There is no Linux shutdown acknowledgement in that
  field. Using it as a substitute for an orderly shutdown risks losing
  pending writes.
- The [Go1 manual, page 33](https://docs.trossenrobotics.com/unitree_go1_docs/_downloads/570715163583be1c0182fb6d4f3b7413/go1_user_manual.pdf#page=33)
  documents the BMS display. [go1-js](https://github.com/dbaldwin/go1-js/blob/main/src/mqtt/go1-mqtt.ts)
  subscribes to the same MQTT topic. Both rely on a producer.
- [Unitree support's reply](https://community.droneblocks.io/t/unitree-go1-bms-not-working/881/4)
  cautions that support varies across robots and batteries. The local
  session history is more specific to this unit.
- The [startup and shutdown section](https://docs.trossenrobotics.com/unitree_go1_docs/_downloads/570715163583be1c0182fb6d4f3b7413/go1_user_manual.pdf#page=11)
  describes an operator procedure. I found no documented Go1 Pro
  interface confirming all four Linux computers have halted and
  independent motor inhibition is in effect.

## Live and isolated checks

On the powered robot the broker accepted the subscription. Over 60 s,
zero messages arrived, including rejected frames. A separate 12 s
passive check saw no IPv4 packets from the motor board on Pi eth0.
The LCM sample contained only terrain and range messages. No board
exposed a Linux battery supply. These are bounded observations, not proof
that every possible hardware interface has been ruled out.

In a private loopback-only network namespace on the Pi, a separate
Mosquitto broker supplied 20% test frames once per second. The actual
monitor reported low_unconfirmed, low after three snapshots, and
unknown after disconnect. Synthetic messages never reached the live
broker. The six-cell plausibility filter has not been validated against
a live frame from this pack. Neither an unverified MQTT report nor
loss of telemetry can authorize a power cut.

## What remains

Obtain a documented, independently powered or isolated read-only pack
feed compatible with this specific pack, or a supported telemetry-only
firmware interface. Verify fresh readings against the physical pack.
Before enabling shutdown, independently verify motor inhibition and
support of the chassis, then validate coordinated operating system
shutdown and write completion across the four boards on a bench.
No power-off or control packets were sent in this investigation.
