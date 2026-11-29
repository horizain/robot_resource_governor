FROM ros:jazzy-ros-base AS builder
WORKDIR /ws/src/robot_resource_governor
COPY . .
RUN apt-get update -qq && apt-get install -y -qq \
    cmake g++ libgtest-dev python3-colcon-common-extensions \
    ros-jazzy-diagnostic-msgs && \
    rm -rf /var/lib/apt/lists/*
WORKDIR /ws
RUN bash -lc "source /opt/ros/jazzy/setup.bash && \
    colcon build --packages-select robot_resource_governor \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF"

FROM ros:jazzy-ros-base
COPY --from=builder /ws/install /opt/robot_resource_governor
COPY config/governor.yaml /etc/robot_resource_governor/governor.yaml
ENTRYPOINT ["/bin/bash", "-lc", "source /opt/ros/jazzy/setup.bash && source /opt/robot_resource_governor/setup.bash && exec \"$@\"", "--"]
CMD ["ros2", "run", "robot_resource_governor", "robot_resource_governor_node", "--ros-args", "--params-file", "/etc/robot_resource_governor/governor.yaml"]
