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
	$(PY) -B tests/test_marker.py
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
	$(PY) -B sim/check_leash.py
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
