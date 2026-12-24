# Hardware

Facts from one Go1 Pro (hardware 1-10-18, firmware 0.1.9 / 0.1.39). Other units can differ.

## Network

| Address | Device | System |
|---|---|---|
| `192.168.123.161` | Raspberry Pi | Debian 10, ROS Melodic. Runs the walking controller `Legged_sport`, the hotspot (`192.168.12.1`), MQTT. |
| `192.168.123.13` | Jetson Nano, head | Ubuntu 18.04, L4T R32.5. Face and chin cameras. |
| `192.168.123.14` | Jetson Nano, body | Left and right cameras. |
| `192.168.123.15` | Jetson Nano, body | Belly camera. The least loaded one; good place for your own software. |
| `192.168.123.10` | Motion controller (MCU) | Low-level UDP port 8007. |

- The robot uses fixed addresses and no DHCP on the Ethernet port. Give your computer `192.168.123.x/24`.
- If the robot is cabled to a LAN, its computers still answer on IPv6 link-local: `ping6 -I <iface> ff02::1` finds them without any address change.
- High-level control: UDP `192.168.123.161:8082`. Packet formats are those of `unitree_legged_sdk` v3.8 (HighCmd 129 bytes, HighState 1087 bytes).

## Protocol traps

- **Air/Pro need the "encrypted" CRC** for commands. State comes back with either CRC, so a wrong CRC looks like a working link with a robot that does not move.
- **One client at a time.** `Legged_sport` ties port 8082 to the first client that sends, until that client is silent for a moment. A forgotten background client blocks every other program. Symptom: no reply at all.
- **MotorState is 38 bytes** in HighState. `free-dog-sdk` reads it with a 32-byte step, so its joint angles and temperatures are wrong. `go1d` uses the correct layout.
- The odometry position in HighState is in a frame that follows the IMU yaw. After the robot is turned by hand, do not compare it with a yaw from another source.

## High-level modes

0 idle, 1 force stand, 2 velocity walk, 5 stand down, 6 stand up, 7 damping (motors off), 8 recovery, 9 backflip, 10 jump yaw, 11 straight hand, 12 dance 1, 13 dance 2.

## Cameras

- Each camera is a UVC stereo fisheye pair: MJPEG, 1856x800, both eyes side by side.
- Unitree's `point_cloud_node` (obstacle detection) holds every camera. A camera allows one reader.
- Plain GStreamer gives frames when the camera is free:
  `gst-launch-1.0 v4l2src device=/dev/video1 ! image/jpeg,width=1856,height=800 ! ...`
- The source of `point_cloud_node` is on the Nanos (`~/Unitree/autostart/camerarosnode/cameraRosNode/src`). The plan is to make it also save frames, so that obstacle detection and image access work together.
- Unitree's autostart files are written again at every boot. A change inside `~/Unitree/autostart` can be lost at reboot.

## Power

Measured on the battery monitor, robot lying with motors off:

| Condition | Current |
|---|---|
| All Unitree camera and audio processes running | 2.7 A |
| Those processes stopped on the three Nanos | 1.95 A |

Standing still draws 5 to 6 A.

## Onboard ROS 2

The onboard systems are too old for a native ROS 2 Humble. Docker works on the Nanos (Docker 19.03): run the image with `--network host --security-opt seccomp=unconfined`. The Nanos have no internet, so load the image with `docker save | ssh ... docker load`.

## Raspberry Pi Wi-Fi

- `wlan1` is the hotspot. `wlan0` (the Pi's own radio) is free for client mode.
- Unitree's `configNetwork.sh` turns `wlan0` off at every boot. `deploy/pi/go1-wifi.sh` turns it on again after that script.
- The Pi's radio did not hold a connection to a WPA2/WPA3 mixed 5 GHz network. A plain WPA2 2.4 GHz network works.

## Camera frames without stopping obstacle detection

Unitree's camera nodes copy each frame into System V shared memory: key `9000 + camera number` (1 face, 2 chin, 3 left, 4 right, 5 belly), 556,804 bytes: a 4-byte status word (0 or 2), then 464 x 400 BGR of **one** eye, 20-25 new frames per second. Any process can attach read-only. `go1-cam` does this. Stereo needs the camera device itself, which has one reader. Unitree computes no depth on the chin camera.

## Lights and speaker

`go1-face` on 192.168.123.13 replaces Unitree's `faceLightServer`, `faceLightMqtt` and `wsaudio`. Install: `deploy/nano/face.sh on`.

| Lights | Meaning |
|---|---|
| Blue, slowly up and down | The computer runs, no controller |
| Weak white | Controller runs, motors off |
| Orange, moving | It stands up, gets up, lies down or jumps: keep away |
| Green | Stands |
| White | Walks. Also a head light |
| Red, blinking | Stopped by a fault |
| Orange, blinking | Battery below 20 % |

Three short tones come when the robot starts to stand up, falling tones after a fault. By hand: `go1ctl light ff8000`, `go1ctl sound horn`, or the control page.

The twelve lights are on `/dev/spidev0.0`: 3.2 MHz, mode 3, two light bits per byte (`00` 0x88, `01` 0x8e, `10` 0xe8, `11` 0xee),
red, green, blue, high bit first, then one zero byte. 145 bytes in all. The speaker is a USB sound card (`plughw:CARD=Device`).

`ukd2udp_client` on the same computer reads the radio tag of Unitree's "follow me" on `/dev/ttyUSB0`. We do not use it.

## Power on only when the robot lies on its belly with the legs folded

This also holds for a stand: start the robot on the floor, then lift it with the power on. On the stand limp legs fall
inward (hips 0.7 to 0.86 rad) and the lower legs stay folded by friction (calves about -2.7). In the belly camera this
looks like hanging legs, but the reading is right: checked on 2026-12-22 after a correct start on the floor.

On 2026-12-24 it was started on the stand. The front calves read -2.97 and -3.03 rad, beyond the mechanical limit of -2.82,
while the chin camera showed them nearly straight. `go1-core` refuses such a start, also with `--gentle`.

The joint sensors appear to know the angle only within one motor turn (gear 6.33, so 0.99 rad at the joint). If the legs are in a wrong position at power-on, a joint can report an angle that is wrong by 0.99 rad, with no error. We saw this: both front hips reported about 0.5 rad outward while the chin camera showed the feet together in the middle, and one motor turn explains the difference. A normal stand pose then drives the legs into each other. Before joint-level control, compare the reported pose with the cameras (`go1-low probe`, `go1-cam`).

## CPU use of Unitree's software (10 s sample, Go1 Pro, 2026-12-20)

100% = one core. Pi has 2 cores, each Nano 4.

| Computer | Process | CPU |
|---|---|---|
| Pi | `programming.py` (phone-app block programming, loops with no pause) | 88% |
| Pi | obstacle, LCM and navigation nodes | about 30% |
| Nano .13 | front depth `point_cloud_node` | 120% |
| Nano .13 | `wsaudio` (phone-app audio over websocket, port 8765) | 119% |
| Nano .13 | chin camera `example_point`, 2 x `mqttControlNode` | 31%, 38% |
| Nano .14 | 2 x depth `point_cloud_node` | 134%, 142% |
| Nano .15 | belly depth `point_cloud_node` | 155% |

Unitree's depth nodes use about 5.5 of the 12 Nano cores. `deploy/nano/go1-trim.sh` (a boot service) stops `programming.py` and `wsaudio`. Stopping both cut the battery current by only 16 mA; the gain is free CPU, mostly on the Pi, which the motor loop shares.

## Security: what listens, and Unitree's remote tunnel (2026-12-20)

- `~/Unitree/autostart/tunnel/run.sh` installs a CloudSail remote-access client (`/usr/local/zhexi/cloudsail`)
  when a 4G modem (`ppp0`) reaches unitree.com. This robot has no modem, so it never installed.
  We removed `tunnel` (and `programming`) from `~/Unitree/autostart/.startlist.sh`; the original is `.startlist.sh.orig`.
- No tunnel processes and no outside connections on the three Nanos.
- On the Pi everything listens on all interfaces without authentication: motion UDP 8082 (Legged_sport),
  ROS master 11311, MQTT 1883/9801, nginx 80/8080, an update-package upload server 9800, SSH with the factory password.
  The robot's own hotspot (wlan1) and any Wi-Fi it joins reach all of these. A firewall is the fix (pending owner decision).

## The "encrypted" CRC of Air and Pro robots

A Go1 Air or Pro answers state requests from the official SDK, so the link looks correct, but it **ignores motion commands** that have the normal CRC. It accepts them when the CRC has Unitree's "encrypted" form (XOR with a constant, then a byte rotation). An Edu robot accepts both.

`go1d` always sends the encrypted form. For the ROS 2 driver, `go1-relay` rewrites the CRC between the driver and the robot.

## Handling

- Give the robot free floor. The ROS 2 driver stands the robot up when it starts and lies it down when it stops.
- Test low-level control only with the robot hung up or lying down.
- The default passwords of the robot are public. Do not put the robot on a network you do not trust.
