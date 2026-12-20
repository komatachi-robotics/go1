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
