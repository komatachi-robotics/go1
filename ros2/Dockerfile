FROM ros:humble-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-unitree-ros ros-humble-teleop-twist-keyboard \
      ros-humble-rmw-cyclonedds-cpp iputils-ping netcat-openbsd \
    && rm -rf /var/lib/apt/lists/*
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc
COPY crc_proxy.py entrypoint.sh /opt/go1/
STOPSIGNAL SIGINT
CMD ["/opt/go1/entrypoint.sh"]
