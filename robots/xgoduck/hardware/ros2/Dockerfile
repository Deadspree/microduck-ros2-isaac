FROM ros:jazzy-ros-base-noble@sha256:87607f86c5b50042f4f0c966554e0e0b8ebf31b95834b7fd37855a81995be363
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions ros-jazzy-geometry-msgs ros-jazzy-std-msgs \
    ros-jazzy-rcl-interfaces ros-jazzy-launch-ros ros-jazzy-sensor-msgs \
    && rm -rf /var/lib/apt/lists/*
COPY ros2_ws/src/xgoduck/xgoduck_bridge /opt/xgoduck_ws/src/xgoduck_bridge
WORKDIR /opt/xgoduck_ws
RUN . /opt/ros/jazzy/setup.sh && colcon build --packages-select xgoduck_bridge
ENV ROS_DOMAIN_ID=83 \
    ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    ROS2CLI_NO_DAEMON=1 \
    PYTHONDONTWRITEBYTECODE=1
COPY robots/xgoduck/hardware/ros2/entrypoint.sh /xgoduck_entrypoint.sh
ENTRYPOINT ["/bin/bash", "/xgoduck_entrypoint.sh"]
