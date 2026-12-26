TARGET := aarch64-unknown-linux-gnu.2.27
VENV ?= $(HOME)/go1/venv
PY ?= $(VENV)/bin/python
MENAGERIE ?= $(HOME)/go1/mujoco_menagerie/unitree_go1
export PY MENAGERIE

.PHONY: setup build check check-rust check-python check-faults bench arm image

setup:
	test -x $(PY) || python3 -m venv $(VENV)
	$(PY) -m pip install -q -r sim/requirements.txt
	test -d $(MENAGERIE) || git clone -q --depth 1 https://github.com/google-deepmind/mujoco_menagerie $(dir $(MENAGERIE))

build:
	cargo build --locked --workspace
	cargo build --locked --release --workspace --bins --examples

# The three groups are independent. Run them together with `make -j3 check`.
check: check-rust check-python check-faults
check-rust: build
	cargo test --locked --workspace
check-python: build
	cd deploy/health && $(PY) -B -m unittest discover
	$(PY) -B -m unittest discover -s deploy/stereo
	$(PY) -B tests/test_perception.py
	$(PY) -B tests/test_stereo.py
	$(PY) -B tests/test_marker.py
	node deploy/health/test_indicator.cjs
check-faults: build
	$(PY) -B tests/test_lockout.py
	$(PY) -B tests/test_faults.py
	mkdir -p target && $(CXX) -std=c++14 -O2 -Wall -Wextra cameras/check.cc -o target/matcher-check && target/matcher-check

# Closed loop: the real go1-core and go1-policy against a MuJoCo motor board.
# Two runs at a time: more load makes the Python board miss its 500 Hz rate.
bench: build
	bash sim/sim_test.sh "vx=0 secs=4" "vx=0.5 secs=4"
	bash sim/sim_test.sh "vx=1.0 secs=4" "vx=2.0 secs=4"
	$(PY) -B sim/check_sim_battery.py
	$(PY) -B sim/check_api.py
	$(PY) -B sim/check_mission.py
	$(PY) -B sim/check_link.py
	$(PY) -B sim/check_field.py
	$(PY) -B sim/delivery.py 1
	$(PY) -B sim/check_remote.py
	$(PY) -B sim/check_start.py
	$(PY) -B sim/check_update.py
	$(PY) -B sim/check_stop.py
	GO1_MAX_VX=1.5 $(PY) -B sim/check_stop.py 1.0
	$(PY) -B sim/check_stand.py
	$(PY) -B sim/check_body.py
	$(PY) -B sim/check_real.py

# Drive a simulated robot in the browser: http://127.0.0.1:8000
.PHONY: drive
drive: build
	$(PY) -B sim/stack.py

# Many robots in parallel, for training on this computer.
.PHONY: fast-sim train
fast-sim:
	MUJOCO=$$($(PY) -c 'import mujoco,os; print(os.path.dirname(mujoco.__file__))') CARGO_TARGET_DIR=target/fast \
		cargo build --release --manifest-path sim/fast/Cargo.toml
MINUTES ?= 40
RUN ?= $(HOME)/go1/runs/walk
train: fast-sim
	$(PY) -B sim/train_walk.py --out $(RUN) --minutes $(MINUTES)

# Binaries for the robot's computers (Jetson Nano, Raspberry Pi). Needs zig and cargo-zigbuild.
arm:
	cargo zigbuild --locked --release --workspace --target $(TARGET)

# ROS 2 Humble image with the community driver and the CRC relay (arm64).
image: arm
	docker build -f ros2/Dockerfile -t go1-ros2:humble .

# Robot diagnostics. Read-only unless an explicit diagnostic rollout is requested.
FLEET = python3 -B deploy/health/fleet.py $(if $(GO1_TRANSPORT),--transport-dir "$(GO1_TRANSPORT)") $(if $(GO1_HOST),--host "$(GO1_HOST)")
.PHONY: go1-check go1-watch go1-update go1-rollback go1-recover go1-watchdog go1-watchdog-install go1-battery
go1-check:
	$(FLEET) plan
go1-watch:
	$(FLEET) watch
go1-update:
	$(FLEET) apply
go1-rollback:
	$(FLEET) rollback
go1-recover:
	$(FLEET) recover
go1-watchdog:
	bash deploy/health/watch_install.sh
go1-watchdog-install:
	bash deploy/health/watch_install.sh persist
go1-battery:
	bash deploy/health/read_pack.sh
