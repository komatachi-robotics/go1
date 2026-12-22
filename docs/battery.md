# Battery

## Read it from the motor board

`go1-watch` shows charge, volts, amps, watts, cell voltages, temperatures and energy used, once per
second. It also shows the handheld remote, the joints and the attitude. No Unitree program is needed.

```sh
go1-watch --robot 60          # on the robot, 60 seconds
go1-watch --robot --json      # one JSON object per line
```

It sends one constant packet with zero torque and zero gains, because the board answers only when it is
asked. It has no code that can move a joint. The motors are limp while it runs: the robot must lie on its
belly, with no other controller running. Tested on the robot on 2026-12-22:
57 %, 21.86 V, 2.52 A. The robot takes 55 W while it lies still with its four computers on.

The pack monitor has ten cell places. This pack uses 0, 1, 4, 5, 6 and 9; the others read 32 mV.


## Measure battery usage

Run `make go1-battery` for a 20-second passive session, or set
`GO1_SECONDS=1800 make go1-battery` for half an hour. For an existing
classic Ethernet capture, run `python3 tools/passive_state.py --usage < recording.pcap`.
Both paths work independently of the motion controller.

The first valid six-cell reading gives instantaneous power. The meter
assumes negative current means discharge, matching the simulator. Verify
this convention against the installed pack. Positive watts indicate drain.
The meter integrates power and current using the trapezoidal rule.

| Field | Meaning |
| --- | --- |
| `usage` | Direct LowState readings |
| `unverified_usage` | Separate estimates for each forwarded source. Never add these to the direct total. |
| `power_w`, `peak_w`, `mean_w` | Latest, maximum observed and time-weighted mean power |
| `net_wh`, `net_mah` | Energy and charge drawn, less any returned to the pack |
| `covered_s` | Duration of valid intervals included in the totals |

Duplicate ticks cannot extend coverage. A tick reset, invalid cell data
or gap over 750 ms breaks the interval. Totals persist across gaps and
remain null until two usable samples form an interval. Compare covered
seconds with the full session length before interpreting totals.
The [simulation check](control.md) uses a fixed 24.576 V and
−1.2 A regardless of gait, so it only tests the measurement pipeline.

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
The bridge and sport controller remain disabled.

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

## Direct electronic state observation

The Pi SDK library with SHA-256
`6d6221004062967a1ca94e0bcbe88cfb2e634efe1f5a6094068002cc631fc9f1`
expands a compressed 24-byte battery block at LowState offset 715 to
34 bytes at SDK state offset 835. SOC is byte 718 on the low wire
and 838 in the expanded structure. The first 14 bytes carry version,
status, SOC, signed current in mA, cycle count and four signed temperature
readings. Each of the next ten bytes expands to a 16-bit value in mV
by multiplication by 32. HighState uses expanded values. Never feed
the 24-byte block directly to the MQTT parser.

On this Pi, in a private network namespace with only a down loopback
interface, the SDK refineState function expanded synthetic LowState
fixtures for SOC 0 through 100. Decoding the expanded battery blocks
and the original packets produced equal readings for all fields.

For a bounded check from this checkout, use the trusted Pi SSH alias.

    ssh HOST 'sudo -n systemd-run --quiet --wait --pipe -p User=pi -p AmbientCapabilities=CAP_NET_RAW -p CapabilityBoundingSet=CAP_NET_RAW -p NoNewPrivileges=yes -p RestrictAddressFamilies=AF_PACKET -p "SystemCallFilter=~sendto sendmsg sendmmsg" /usr/bin/python3 -IB -' < deploy/health/state_bms.py

The diagnostic opens a Linux packet listener for 20 seconds. It binds
no UDP port, transmits nothing and does not change services or start
a session. Only aggregate counts and the last decoded battery record
per source received in the final two seconds are printed. Receipt time
does not establish sensor freshness. Source headers are unauthenticated,
replay and packet corruption are possible, and cell layout is unverified
on the installed pack. An empty recent object means no recent match.
Never use these observations to initiate shutdown or authorize motion.

Even the [SDK joystick example](https://github.com/unitreerobotics/unitree_legged_sdk/blob/go1/example/example_joystick.cpp)
starts a LowCmd send loop alongside the receiver. No documented standalone
battery request was identified in the installed SDK.

On the locked-out Pi a 20.01 s run counted 13,498 IPv4 datagrams,
zero from 192.168.123.10 and zero UDP packets with source port 8007
or 8082. The absence of matches in this window precedes BMS parsing.
This observation covers traffic visible to the Pi only.

For HighState the reader accepts both the [Go1 support guide's
feedback flag](https://github.com/UnitreeSupport/Unitree_Docs/blob/master/docs/get_started/Go1_Edu.md)
of 0x00 and the [Go1 SDK HIGHLEVEL constant](https://github.com/unitreerobotics/unitree_legged_sdk/blob/go1/include/unitree_legged_sdk/comm.h)
of 0xee. This compatibility change applies only to the 1087-byte
diagnostic input from the expected high-level source. It has no effect
on the count of UDP datagrams observed before parsing.

During a second 20.01 s run the Pi sent two ordinary ICMP echo requests
to the known board. Both replies arrived and the observer counted two
IPv4 packets from the board among 13,710 IPv4 packets total. Zero UDP
packets came from either state port. The board was reachable during
this test. No controller request or power command was sent.

## Direct display without the vendor applications

Run `make go1-battery` with the trusted Pi SSH alias or set
`GO1_TRANSPORT="$HOME/go1/tools"` for this operator's wrapper directory.
The reader accepts a positive integer duration in seconds.
It reads the Linux packet socket and parses the compressed feedback
directly. It never binds a controller UDP endpoint, sends an SDK request,
or loads Unitree libraries. The systemd transient unit limits address
families and blocks network send calls. Only aggregate counts and decoded
battery observations leave the observer.

The battery_pct field requires three advancing LowState ticks, plausible
six-cell values and receipt within 750 ms. A real 0% remains valid.
The live command exits nonzero if no source has fresh power at completion.
The counter check cannot authenticate telemetry, distinguish an entire
replayed stream or prove the BMS refreshed its own samples. Do not feed
these records into the independent monitor or shutdown automation.

During the post-restore test a 35-second all-protocol observation on the
Pi saw 32,482 frames. Only two frames came from the board's observed
Ethernet address, both replies to ordinary ICMP echo requests. There
were no UDP packets beginning with the expected state header on any
port. The separate Pi UART driver reported zero RX bytes. These checks
are limited to what reached the Pi. The installed SDK's BmsCmd contains
an off field and reserved bytes. Its UDP interface retrieves charge
inside state feedback. No battery-only read was found there.

For a synthetic check, run the following from the trusted deploy/health
directory on an isolated Linux test computer. The child must use its
own network namespace containing only loopback. The command needs
permission to create that private namespace. It sends synthetic feedback
only to its own loopback and never calls the motion protocol.

```sh
sudo systemd-run --quiet --wait --pipe -p "User=$(id -un)" -p "WorkingDirectory=$PWD" \
  -p PrivateNetwork=yes -p "AmbientCapabilities=CAP_NET_RAW CAP_NET_ADMIN" \
  -p "CapabilityBoundingSet=CAP_NET_RAW CAP_NET_ADMIN" -p NoNewPrivileges=yes \
  -p RuntimeMaxSec=10 /usr/bin/python3 -EsB lowstate_drill.py "$(readlink /proc/self/ns/net)"
```

On the Pi all 25 synthetic packets were decoded. The display changed
from unknown to 23% and back to unknown after feedback stopped.

## What the installed controller does before receiving state

The Pi sport executable had SHA-256
`032f817428ec3381a7629b88691982f846937cd44671546be2c2a9bc9161488d`.
Static inspection of MiniCheetahHardwareBridge::run found the following
sequence. The executable was never started for this check.

| Observed call or comparison | Location in this build |
|---|---|
| Initialize a LowCmd and stage it with SetSend | 0x18ed38, 0x18ed70 |
| Send in a startup loop | 0x18ed94 |
| Receive and unpack LowState | 0x18ee04, 0x18ee10 |
| Compare the 16-bit field at state offset 20 | 0x18ee14–0x18ee1c |
| Stage and send another low-level command | 0x18ee80, 0x18eea4 |

The recorded startup log contains both the wait and check-passed messages.
The first comparison is the header's bandWidth field. It establishes
neither valid pack data nor physical motor isolation. The installed
library's layout puts expanded charge at byte 838 and board tick at 885.
The compressed feedback offsets are 718 and 755 respectively.
This traces the host implementation. The embedded board's firmware was
not present in the inspected Pi SDK or autostart tree. The trace cannot
establish which other requests that firmware might recognize.

### Reproduce the receive-only experiment

From the checkout use the trusted Pi SSH transport. The helper pins the
SDK library, builds in RAM and runs with a private network, private devices,
loopback endpoints and a syscall filter blocking network send calls.

```sh
ssh pi "$(cat deploy/health/sdk_receive_check.sh)" < deploy/health/sdk_receive_check.cc
```

The test bound a loopback peer, constructed an SDK UDP client with an
explicit loopback destination and called Recv and GetRecv 100 times.
The trace counted 101 receive calls including the final peer check,
no network send attempts and no peer datagrams. The SDK reported 614
command bytes, 807 compressed state bytes and 937 expanded state bytes.
No SDK library is needed by our Rust controller or passive reader.

The normal controller and all other Rust callers now share a single
length and level check in LowState::decode. It accepts 807 or 820 bytes
with the low-level feedback header. This check alone cannot determine
whether a matching packet contains fresh or authentic battery data.

### Outstanding firmware question

For a Go1 Pro with the board version identifiers in [hardware](hardware.md),
is there a documented way to request or subscribe to BmsState while
the motor output stage is independently inhibited, without entering
joint-control mode or starting sport mode? Which firmware versions
support that, and which readback confirms inhibition across communication
loss and reboot? The installed public headers do not answer these questions.

## Application feedback socket found in the installed binaries

The previous inspection correctly located the HighState BMS field but
missed the separate application socket. The following offsets refer only
to the appTransit and Legged_sport hashes above. The observed installed
versions were appTransit 1.5.0 and sportMode 0.1.40. Neither executable
was launched for this inspection.

| Binary and routine | Evidence from AArch64 code |
|---|---|
| appTransit, Custom constructor | The object at +0x158 binds port 8084 and targets the Pi's own 192.168.123.161 port 8010. Its receive length is HIGH_STATE_LENGTH. The constructor also sets up distinct sockets for a small board message and the ordinary high-level command channel. |
| appTransit, RobotControl | At 0xc670 GetRecv reads HighState into +0x419. The instructions at 0xc8d4–0xc904 copy 16 + 16 + 2 bytes from +0x75c to +0x8ad. The difference 0x75c − 0x419 is 835. |
| appTransit, MQTT publication | At 0xcba0 the topic is bms/state. The payload at 0xcbb0 is +0x8ad and its length at 0xcbc8 is 34. The smaller raw receive buffer is not the source of this copy. |
| Legged_sport, MiniCheetahHardwareBridge constructor | At 0x18e340–0x18e368 the object at +0x368f88 binds 8010. Its outbound size resolves to HIGH_STATE_LENGTH, 1087 bytes. |
| Legged_sport, runAppStateSend and runHighStateSend | At 0x18d878 and 0x18d7f8 respectively, both select the same state buffer at +0x368939. The application route depends on the running sport process. |

The passive reader now recognizes the Pi-local 8010 to 8084 response
as AppState. It also checks the ordinary 8082 HighState path. These
messages lack the LowState board tick. The live display shows forwarded
charge under unverified_pct only after three distinct, agreeing payloads
within 750 ms. It keeps battery_pct null without direct advancing
LowState. Forwarded power remains separately labeled.
No reader sends a request to these endpoints.

In a private namespace the drill recognized 20 simulated AppState and
25 LowState packets and cleared both readings after traffic stopped.
An 18-second live observation found zero UDP packets from the three
state source ports. Port 8010 had no bound service while sport was
disabled. The on-disk Pi executable describes only the host side of
the exchange. It cannot establish the capabilities of firmware running
on the separate motor board.

## Hardware and software trace, 22 December

The [Go1 internal architecture, page 10](https://docs.trossenrobotics.com/unitree_go1_docs/_downloads/570715163583be1c0182fb6d4f3b7413/go1_user_manual.pdf#page=10)
shows the battery exchanging data with power management. It omits the
electrical link from there to the master controller. The drawing labels
the leg motor connections 485. It gives no battery bus pinout. The
[software manual](https://docs.trossenrobotics.com/unitree_go1_docs/_downloads/23a15b8ec933927ef4ee1ba8f70abba6/go1_software_manual.pdf)
describes the UDP to LCM bridge. The diagram below combines the published
architecture with the code paths found on this machine. The dashed edge
marks the gap in the hardware documentation.

```mermaid
flowchart TD
    B[Smart battery] <--> P[Power management]
    P -. undocumented internal link .-> M[Master controller]
    M -->|485| J[Leg motors]
    M -->|LowState via Ethernet| R[Passive reader]
    M -->|LowState| S[Legged_sport disabled]
    S -->|HighState on 8010| A[appTransit disabled]
    S -->|HighState on 8082| D[ROS 2 driver]
    D --> T[ROS bms_state]
    A -->|34 bytes on bms/state| Q[MQTT monitor]
    M -->|LowState| L[SDK low state bridge]
    S -->|HighState| H[SDK high state bridge]
    H -->|LCM_High_State| R
    L -->|LCM_Low_State| R
```

Arrows trace feedback only. The stock bridges can also transmit commands.
The installed SDK's lcm_receiver_low.cpp calls mylcm.Send(cmd) and
lcm_server_low.cpp calls udp.SetSend(cmd) and udp.Send(). They were left
stopped. The local ROS 2 driver returns high_state_.bms from get_bms()
and sends commands in its receive loop. The running Pi node_lcm carried
terrain and range traffic. In 25 seconds the Pi saw 2,501 terrain_height
and 1,250 range_merged messages. No SDK state appeared on the Pi or
three Nanos. The Pi ROS master listed 27 published topics without a BMS
publisher. Eleven battery and state MQTT subscriptions were accepted
and delivered zero messages in 25 seconds.

The separate 37-byte board reply in appTransit is used for firmware
status. RobotControl reads it at object offset 0x884. At 0xc5f4–0xc63c
it copies progress to 0x964 and maps verification status to 0x968.
The publications at 0xca0c and 0xca7c use those fields for
firmware/upgrade/progress and firmware/upgrade/md5ok. The bms/state
publisher at 0xcbb0 takes a separate HighState-derived buffer.

The Pi's registered I2C device at 10-0051 is the RTC. Nano13's CP2102N
bridge is referenced as /dev/ttyUSB0 by the running ukd2udp_client
from 03persontrack. No serial port was opened.

### Expanded state observation

The passive reader accepts unfragmented LC02 state messages from the Pi
to 239.255.76.67 port 7667. The SDK publishes 937-byte LowState and
1087-byte HighState structures with the BMS at offset 835. The LCM
sequence number cannot refresh a reading. LowState also needs advancing
board ticks at offset 885. Forwarded observations remain diagnostic
under unverified_pct and never open the maintenance gate.

In a private loopback-only network namespace on the Pi, two instances
of the installed SDK's LCM class published synthetic state. The reader
observed 23 packets of each kind, displayed the injected 37% separately
for both and expired both after silence. The live 18-second check saw
zero board IPv4 packets and zero matching states. No live SOC follows
from the isolated test.
