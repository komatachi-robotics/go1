# Go1 user diagnostics

The Pi and three camera Nanos run komatachi-health.service in their
existing user sessions. Every ten seconds a low-priority process stores
CPU use, load, memory, swap, home filesystem space, thermal zone 0
and eth0 traffic, drop and error deltas in RAM. The 60-sample window
resets on service restart. It checks selected deployed files against
health.sha256 at startup and every five minutes. This detects accidental
changes and does not authenticate the host. There is no remote listener.

From the checkout, use an existing trusted SSH host alias for each computer.

    ssh HOST 'python3 -B -' < robot/health/status.py

Exit status 1 flags stale data, hash mismatches, expired Nano offsets
or dropped, errored or unknown eth0 counters. Read the actual fields.
Battery percentage is unavailable on these hosts. No active telemetry
requests, shutdown automation or motor commands are part of this monitor.
Health status cannot determine whether the robot is safe to operate.

## Installation and recovery

The scripts assume the existing front-v1 layout and verified Unitree
host identities. Run only on an identified Go1 diagnostic host. The
staging script accepts trusted local package output only.

    bash robot/health/package.sh | ssh HOST "$(cat robot/health/stage.sh)"

The installer saves the original Nano Python files under ~/go1/health-v1
and verifies the expected previous release. It installs files individually
using a same-directory temporary file, fsync, rename and directory fsync.
An interrupted deployment can leave a mixture of versions. Verify the
hashes and repeat the same deployment to finish. This protection applies
to the installed files only. It cannot prevent media or filesystem damage.

Nano clock samples now live in XDG_RUNTIME_DIR, reached through the clock
symlink in front-v1. Two consistent samples are required. The initial
retry is two seconds and normal refresh is twenty seconds. Deployment
restarts only these diagnostic adapters and health sampling. Expect a
brief gap in aligned copies. Original camera nodes keep ownership.

The audio server on nano13 was stopped separately for this boot with
operator consent. No startup entries were edited. This package never
stops or starts audio.

## Startup checks

The health service and the existing diagnostic camera services now run
recover.py before starting. Each checks only its own fixed list of files.
The health group covers health.py and power.py. Nano groups cover sync.py
and aligned.py. The Pi clouds group covers cloud_maps.py, cloud_check.py
and the deployed cloud_map worker. Verified copies live beside the
monitor in ~/go1/health-v1. No service starts a motor process.

Only absent or zero-byte files can be repaired. The hook checks the
whole group and required backup hashes before writing. It refuses to
overwrite nonempty differences and stops startup on an invalid backup.
It does not repair units, the manifest, the hook itself, replay fixtures,
vendor software or the operating system. Same-device copies cannot
recover from a failed storage device. The separate LabWired archives
include diagnostic service files and the Pi and head Nano replay inputs
listed in their manifests. Keep those archives private.

On the Pi, a disposable RAM directory was used to remove one file and
truncate another. The hook restored both, the hashes matched and the
isolated health sampler produced a fresh snapshot. The deployed service
pre-start checks were also verified. This is a process and file recovery
test. No hardware power interruption or robot reboot was performed.

## Battery observability

Run python3 -B ~/go1/health-v1/status.py on each host to read its snapshot.
On the Pi, a missing fresh MQTT reading sets an explicit issue and
status.py exits with code 1. Unknown means no valid charge reading.
No Linux power_supply device was visible on any of the four boards. The Pi LCM sample carried only terrain_height
and range_merged. A regulator alarm cannot provide pack capacity.

The optional GO1_PACK_SUPPLY variable selects a verified Linux power_supply
device by name. It must represent the robot pack, report type Battery,
present 1 and capacity 0 through 100. No device is selected automatically.
The advisory threshold of 25 percent is a software default. Confirmation
requires three consecutive samples no more than 15 seconds apart.
Stale status is unknown. Tests use synthetic inputs. This code never
initiates shutdown. A verified charge source and independent confirmation
that the robot can safely lose computer power remain prerequisites for
any automated shutdown design.

On the Pi, unless GO1_PACK_SUPPLY is set, the health monitor subscribes
to bms/state on the loopback Mosquitto broker. This matches the installed
webMonitor source and the 34-byte SDK BmsState layout. bms_messages counts
all messages, even rejected ones. Retained and duplicate messages do not
refresh the reading. The monitor rejects malformed records, invalid
percentages and implausible six-cell reports. Receipt time is local.
There is no independent source timestamp or authentication of pack data.
A frame must be at most five seconds old when sampled. status.py clears
the displayed percentage after 15 seconds from receipt. Disconnection
invalidates the reader immediately and appears on the next snapshot.

The installed appTransit binary references both bms/state and controller
commands. It was left disabled. The health service never starts that
bridge, publishes MQTT data or opens a motor socket. An accepted subscription
with zero messages is evidence only of broker connectivity. The isolated
test used a separate network namespace with only loopback, a temporary
broker and synthetic BMS messages. No synthetic data went to the robot broker.
