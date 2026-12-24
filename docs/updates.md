# Updates and diagnostics

## Our controller

```bash
make arm
deploy/pi/start.sh update
deploy/pi/start.sh back
```

`deploy/pi/switch.py` does the work on the Pi, so a lost connection does not stop it halfway.

1. Every file must match its checksum.
2. The robot must lie. If it stands, nothing changes.
3. The new version runs without motor permission. For 3 s without a break the motor board must answer and the robot must be ready.
4. Only then `current` points to the new version, in one step. After a power cut the robot starts the old or the new version, never a mixture.
5. The new version starts in the mode of the old one and is checked again. If it fails, the old version comes back.

The Pi keeps the present version, the one before and two more. `sim/check_update.py` tests a good, a damaged and two
broken versions. **Not yet run on the robot.** The rest of this page is about the older diagnostic programs.

## Diagnostic programs

The Pi and three camera Nanos run komatachi-health.service in their
existing user sessions. Every ten seconds a low-priority process stores
CPU use, load, memory, swap, home filesystem space, thermal zone 0
and eth0 traffic, drop and error deltas in RAM. The 60-sample window
resets on service restart. It checks selected deployed files against
health.sha256 at startup and every five minutes. This detects accidental
changes and does not authenticate the host. There is no remote listener.

From the checkout, use an existing trusted SSH host alias for each computer.

    ssh HOST 'python3 -B -' < deploy/health/status.py

Exit status 1 flags stale data, hash mismatches, expired Nano offsets
or dropped, errored or unknown eth0 counters. Read the actual fields.
Battery percentage is unavailable on these hosts. No active telemetry
requests, shutdown automation or motor commands are part of this monitor.
Health status cannot determine whether the robot is safe to operate.

## Routine updates on the four existing boards

Run from a trusted checkout. SSH aliases pi, nano13, nano14 and nano15
must have verified host keys. On the existing operator Mac use the
trusted wrappers with the first line below. Omit it for SSH aliases.

```sh
export GO1_TRANSPORT="$HOME/go1/tools"
make go1-watchdog
make go1-check
make go1-watch
make go1-update GO1_HOST=nano15
make go1-update
make go1-rollback GO1_HOST=nano15
```

These are separate operations. Check is read-only and returns a failure
when a release is blocked. Watch repeats it every ten seconds until
interrupted. Restart watch after changing local code. Review the
reported differences before an update. The updater uses the checkout
including uncommitted changes. It updates only health.py, power.py,
status.py and the Nano sync.py and aligned.py adapters. The Pi cloud
worker, unit configuration, vendor readers and boot settings stay in place.

Each Pi fleet check also compares seven launch files in both Unitree
autostart trees against the local startup baseline. Missing files,
changes, known controller processes and matching local or connected UDP
ports block the check. The audit reads files and the current process
and socket tables without contacting a controller. The snapshot cannot
rule out other launch paths, short-lived processes or physical motion.
The startup baseline grants no permission to operate the robot.

One low reading (25% or below) blocks new updates immediately. A
missing, stale, duplicated or unverified reading also blocks updates.
Three consecutive independent readings at 30% or higher are required
to resume. The 25% threshold follows the existing advisory and the
five-point recovery margin is a software maintenance choice. These
are not manufacturer shutdown limits. The Pi currently lacks an
independent pack feed. MQTT alone cannot open the gate. The gate
does not stop an in-progress transaction, running workloads or motors.
The Pi sampler logs changes to the gate after installation.

The updater checks all four hosts, then rechecks the Pi before each
changed board in order nano15, nano14, nano13, pi. It verifies checksums,
board role, startup guards, clock validity, snapshot age and available
space. It serializes local transactions with an advisory lock, saves both
versions by digest, journals the change, then restarts only affected
diagnostic services and waits for fresh health and active units.
A failed switch attempts to restore that board. Earlier successful
boards remain updated. A rerun skips unchanged files. Rollback swaps
the last two versions on one board and requires a healthy preflight.

If an interrupted write leaves a pending journal, verify stable power
and run `make go1-recover GO1_HOST=nano15` for the affected host.
This explicit repair only restores the pre-transaction files recorded
in that journal. It can run when routine health or battery checks are
unavailable. It refuses unknown file changes. Inspect the result with
go1-check. Backups share the onboard disk. An SSH failure can leave
an uncertain result. Verify before retrying.

## Pi supply watchdog

`make go1-watchdog-install` provisions the pinned read-only observer
as a persistent Pi user service. It verifies source hashes, checks the
Pi supply alarm and refuses to replace different files. It only adds
the observer and its checksum preflight. It can be installed when pack
telemetry is missing so that monitoring survives a restart. It does
not release the fleet update gate or start any pack, camera or motor
driver. It is enabled for the Pi user session, so it depends on that
session starting. Verify after startup using `make go1-check` or
`systemctl --user status komatachi-pack-watch.service` on the Pi.
To disable this observer use `systemctl --user disable --now
komatachi-pack-watch.service` on the Pi. Routine updates then remain
blocked.

`make go1-watchdog` reports an active instance. On a Pi without the
installed unit it starts a temporary copy in RAM for the current boot.
The observer reads the [Linux Raspberry Pi undervoltage alarm](https://docs.kernel.org/hwmon/raspberrypi-hwmon.html)
and the existing health snapshot once per second. It writes one atomic
runtime file and logs changes in state. An absent, expired (over three
seconds), or negative readiness report blocks routine fleet releases.
After startup or a supply alarm the input must read normal for 30 seconds.
That interval is a software maintenance margin. A healthy regulated
supply says nothing about remaining pack capacity. This observer issues
no commands to devices, power services or motors.

## Legacy installation and recovery

The original bootstrap below predates the battery gate and journal.
Keep it out of routine updates.

The scripts assume the existing front-v1 layout and verified Unitree
host identities. Run only on an identified Go1 diagnostic host. The
staging script accepts trusted local package output only.

    bash deploy/health/package.sh | ssh HOST "$(cat deploy/health/stage.sh)"

The installer saves the original Nano Python files under ~/go1/health-v1
and verifies the expected previous release. It installs files individually
using a same-directory temporary file, fsync, rename and directory fsync.
An interrupted deployment can leave a mixture of versions. Verify the
hashes and repeat the same deployment to finish. This protection applies
to the installed files only. It cannot prevent media or filesystem damage.

Nano clock samples now live in XDG_RUNTIME_DIR, reached through the clock
symlink in front-v1. Two consistent samples are required. The initial
retry is two seconds. Refresh is nine seconds during clock slew, then
twenty seconds when stable. A failed request backs off for 32 seconds. Deployment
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

## Independent pack adapter

An explicitly configured GO1_READER_PACK_ID takes priority over MQTT
and sysfs. It selects a local snapshot adapter. It does not activate a
physical device. Use only a verified reader for the installed pack.
A separate local producer running under the monitor's UID must write
$XDG_RUNTIME_DIR/go1-pack.json via temporary file and atomic rename.
Use mode 0600. A sample for tests might look like this.

    {"pack_id":"fixture","boot_id":"<Linux boot ID>","valid":true,"sequence":8,"sample_s":20.1,"soc":23}

The boot ID comes from /proc/sys/kernel/random/boot_id on the receiving
computer. sample_s is the local monotonic time of the measurement.
Never refresh the timestamp of a cached value. sequence must advance
for the duration of the boot. soc must be an integer from 0 to 100.
Wrong IDs, repeated samples, timestamps over five seconds old and
malformed records yield unknown. No fallback is allowed when this reader
is configured. A process running under the same UID can forge a snapshot.
The data is for diagnostics only. No power command is available.

The indicator_range helper in power.py implements the battery display
table on [page 15 of the Go1 manual](https://docs.trossenrobotics.com/unitree_go1_docs/_downloads/570715163583be1c0182fb6d4f3b7413/go1_user_manual.pdf#page=15).
Use LED1 through LED4 in order. A steady lamp is 1, a flashing lamp is
F and an unlit lamp is 0. Determine flashing over time. A single still
image can be ambiguous. All dark and invalid patterns return unknown.
The result is a charge interval and cannot trigger the drill.

## External monitor driver

`vedirect.py` is an optional Linux adapter for the
[Victron VE.Direct TEXT protocol](https://www.victronenergy.com/upload/documents/VE.Direct-Protocol-3.34.pdf).
It supports the product IDs listed in PRODUCTS. No native Go1 battery
protocol or electrical compatibility is implied. No such monitor was
present on this Pi. Do not connect this software to a robot controller
port or attach a serial adapter to pack terminals.

On a bench with an independently installed and calibrated monitor,
use a dedicated USB serial device under /dev/serial/by-id. The reader
uses 19200 baud, 8N1, no flow control, no application writes and a
bounded checksum parser. It expects one live PID block per second
with SOC in per mille, V, I, Alarm and AR. It rounds charge down to
whole percent. It withholds the first valid block, invalidates on
checksum or alarm errors, and clears valid status after missing data.
The Linux receipt timestamp and sequence cannot detect a monitor
replaying cached measurements. An adapter serial ID identifies the
interface only. The operator must independently verify the actual
pack and compare readings across charge levels before integration.

For an isolated bench session install the reader in ~/go1/health-v1/
and its supplied unit in ~/.config/systemd/user/. Create a private
~/.config/komatachi/pack.env with GO1_USB_MONITOR (absolute by-id
path), GO1_MONITOR_PID (hex product ID), and GO1_READER_PACK_ID
(verified pack label). Run `systemctl --user daemon-reload` then
`systemctl --user start komatachi-pack-reader.service`. Check the
runtime snapshot before separately configuring the health sampler
with the matching GO1_READER_PACK_ID. Do not run two snapshot writers.
The reader is excluded from automatic fleet updates. The provided
unit has no boot enablement. Synthetic serial data belongs only in a
private test directory and must never feed a production gate.

## Offline shutdown drills

Run the following on an isolated Linux test machine.

    python3 -B -m unittest discover -s deploy/health
    python3 -B deploy/health/reader_drill.py
    python3 -B deploy/health/shutdown_drill.py

The reader drill uses a private test home. The coordinator drill uses
synthetic inputs with simulated support and motor interlocks. Four child
processes write and sync separate checkpoints. The coordinator verifies
all four acknowledgements, then asks the three Nano stand-ins to exit.
Only after those exits are confirmed may the Pi stand-in exit. A missing
acknowledgement or failed gate blocks subsequent phases. Cleanup terminates
only the drill's own child processes. This tests synchronization and
ordering, not operating system halt, physical motor isolation, hardware
write persistence after a power cut or recovery from a partial real halt.
The drill is excluded from the diagnostic deployment archive.

## Local LED check when electronic telemetry is unavailable

Open [indicator.html](../deploy/health/indicator.html) in a browser. It works offline and
has no robot connection. Use only a clear view from a safe distance.
For a manual reading, observe for several seconds and enter all four
lamps. See [the Go1 display table, page 15](https://indrorobotics.ca/wp-content/uploads/2024/07/go1_user_manual.pdf#page=15).
Charging patterns are different.

The experimental clip reader needs a steady view for at least seven
seconds. Mark the centers of LED1 through LED4 on the first frame.
At the displayed image resolution the bright centers should span
roughly 4 to 10 image pixels with dark surrounds and at least 18 pixels
between lamps. The reader samples six seconds of local contrast and
requires repeated transitions to classify flashing. It can miss flashes
or mistake glare for an illuminated lamp. A recorded range describes the
clip only. It never writes a percentage or authorizes power changes.
Run node deploy/health/test_indicator.cjs to check the classification rules.

## Diagnostic mapper upgrade

The ARM64 cloud worker has two accepted builds, pinned in upgrade_cloud.py.
This separate maintenance script requires the matching install_file.py
and recover.py beside it. On the Pi run `python3 -B upgrade_cloud.py PATH`
with the tested executable. It preserves a recovery copy for each digest,
replaces the worker and updates its two checksum manifests. Restart only
komatachi-clouds.service in the user session and verify its child digest.
An interrupted switch can leave disagreeing manifests. Repeat with the
same verified file or restore the previous build using the same script
with ~/go1/health-v1/backup-OLD_DIGEST as PATH. The normal health package
preserves the installed version. Check [the benchmark](perception.md)
before changing the accepted builds.

For a Linux integration check, `python3 -B deploy/health/serial_drill.py`
creates a private runtime directory and pseudo-terminal. It exercises
the external reader, health sampler and power watchdog with synthetic
23% readings followed by silence. It verifies the block remains in
place during low charge and after loss of telemetry. The watchdog
still reads the host's real supply alarm if present.

## Battery fallback without Unitree applications

See [direct packet display](battery.md#direct-display-without-the-vendor-applications)
for `make go1-battery`. It only observes existing feedback.

The offline [indicator page](../deploy/health/indicator.html) can also capture eight seconds
from a browser camera after an explicit click and permission. It requests
no microphone and keeps the recording in memory. Cancellation or hiding
the page stops capture. If the browser disallows camera access, use a
saved clip. Use this only when all four lamps are already visible from
a safe distance. Select them in LED1–LED4 order. The result is a visual
range estimate only. No value is sent to the Pi.
