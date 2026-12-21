TARGET := aarch64-unknown-linux-gnu.2.27

test:
	cargo test --workspace

# Binaries for the robot's computers (Jetson Nano, Raspberry Pi). Needs zig and cargo-zigbuild.
arm:
	cargo zigbuild --release --workspace --target $(TARGET)

# ROS 2 Humble image with the community driver and the CRC relay (arm64).
image: arm
	docker build -f ros2/Dockerfile -t go1-ros2:humble .

.PHONY: test arm image

# Read-only unless an explicit diagnostic rollout is requested.
FLEET = python3 -B robot/health/fleet.py $(if $(GO1_TRANSPORT),--transport-dir "$(GO1_TRANSPORT)") $(if $(GO1_HOST),--host "$(GO1_HOST)")
.PHONY: go1-check go1-watch go1-update go1-rollback go1-recover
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
.PHONY: go1-watchdog
go1-watchdog:
	bash robot/health/watch_install.sh
.PHONY: go1-watchdog-install
go1-watchdog-install:
	bash robot/health/watch_install.sh persist
.PHONY: go1-battery
go1-battery:
	bash robot/health/read_pack.sh
