# Build from the repository root, after `make arm`:  docker build -f ros2/Dockerfile -t go1-ros2:humble .
FROM ros:humble-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-unitree-ros ros-humble-teleop-twist-keyboard \
      ros-humble-rmw-cyclonedds-cpp iputils-ping \
    && rm -rf /var/lib/apt/lists/*
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc
COPY target/aarch64-unknown-linux-gnu/release/go1-relay ros2/entrypoint.sh /opt/go1/
STOPSIGNAL SIGINT
CMD ["/opt/go1/entrypoint.sh"]
