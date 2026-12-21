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
