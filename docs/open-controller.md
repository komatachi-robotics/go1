# Open-source Go1 controller

Unitree supplies two different layers. The Pi application
`Legged_sport` turns high-level commands into joint targets. The embedded
motor board runs the current loops and supplies joint and battery feedback.
The original app bridge `appTransit` forwards a battery record to MQTT.
Starting either vendor application is unnecessary for the simulation below.

## What runs from source

| Component | Implementation | Remaining dependency |
|---|---|---|
| Gait inference | Rust `go1-policy`, 50 Hz target | [MIT-licensed Walk These Ways weights](../models/README.md) |
| Joint targets, watchdogs, fault latching | Rust `go1-core`, 500 Hz target | Standard OS libraries and the Rust libc crate |
| Wire records and battery decoding | Rust `go1-proto` | Rust standard library |
| Simulated motor board | [Python adapter](../tools/sim_mcu.py) | MuJoCo, NumPy and the Go1 Menagerie model |
| Physical joint and battery electronics | Unitree board and pack | Firmware outside this repository |
| Physical camera acquisition | Stock Nano processes feed diagnostic adapters | Vendor acquisition still in service. [Standalone stereo](native-stereo.md) passed replay tests on three Nanos. |

The repository's [MIT license](../LICENSE) covers the project code.
External firmware, model assets and dependencies retain their own licenses.
The Pi controller and policy do not link the Unitree SDK. A firmware
replacement, a hardware release and a validated automatic shutdown system
are still outstanding. See the [simulation benchmarks](controller-benchmarks.md).

## Reproduce the simulation

Use an isolated host with no forwarding to hardware. Install Rust, Python
with MuJoCo and NumPy, Bash and bc. Set MENAGERIE to the directory containing
the Go1 scene.xml from MuJoCo Menagerie and PY to the Python interpreter.
Set CARGO_TARGET_DIR to an absolute path on the build volume. From the
repository root run these commands. Cargo needs cached dependencies for
offline builds, which can be populated with `cargo fetch --locked`.

```sh
cargo tree --locked --offline -p go1-core -p go1-policy -e normal
cargo test --locked --offline --workspace
cargo build --locked --offline --workspace
cargo build --locked --offline --release -p go1-core -p go1-policy
python3 -B tools/test_lockout.py
python3 -B tools/test_faults.py
OUT="$(mktemp -d "$CARGO_TARGET_DIR/bms-walk.XXXXXXXX")" python3 -B tools/check_sim_battery.py
```

The last check runs a four-second walking command inside a longer
simulation session. It verifies the battery reports while the policy
owns the control connection. The synthetic pack has 90% charge,
six cells at 4096 mV each and a current of −1200 mA. These fixed
values test the data path. They do not model discharge.

## Battery output

In simulation, an optional GO1_SIM_BMS variable selects a UDP destination
in the form `127.0.0.1:PORT` with a nonzero port. Leave it unset to disable
the output. The observer never subscribes to the joint control socket.
The controller sends JSON from a separate nonblocking socket at most
five times per second. It drops a report if the socket cannot send.
Every report includes `simulation: true`. Keep simulated reports separate
from live monitoring. The channel has no power or motor commands.

Valid reports include the board tick, charge percentage, signed current
in mA, cycles, raw BMS status, firmware version bytes, four temperatures
in °C, six cell voltages and their sum in mV. Three consecutive reports
at or below 25% produce a low advisory. This is a simulation default.
A controller fault, stale state or implausible six-cell layout produces
unknown with null charge. The existing safety gate still treats zero
charge as an invalid motor state. Consumers must expire missing reports
themselves. The smoke check allows at most 750 ms between samples.

The compressed feedback format and independent SDK comparison are
documented in [battery telemetry](go1-battery-path.md). A decoder
needs a source of fresh packets. The simulation sender cannot retrieve
charge from the physical pack.
