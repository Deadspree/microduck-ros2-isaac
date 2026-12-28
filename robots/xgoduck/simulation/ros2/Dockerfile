# ROS Jazzy / Ubuntu Noble / Python 3.12, isolated from the lab host.
FROM ros:jazzy-ros-base-noble@sha256:87607f86c5b50042f4f0c966554e0e0b8ebf31b95834b7fd37855a81995be363

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-venv python3-colcon-common-extensions \
    ros-jazzy-sensor-msgs ros-jazzy-rosgraph-msgs ros-jazzy-launch-ros \
    ros-jazzy-geometry-msgs ros-jazzy-rcl-interfaces \
    ros-jazzy-nav-msgs ros-jazzy-tf2-ros ros-jazzy-tf2-ros-py \
    ros-jazzy-tf2-msgs ros-jazzy-tf2-tools graphviz \
    ros-jazzy-robot-state-publisher ros-jazzy-urdf ros-jazzy-visualization-msgs \
    libegl1 libegl-mesa0 libgl1-mesa-dri libgl1 \
    && rm -rf /var/lib/apt/lists/*
RUN python3 -m venv --system-site-packages /opt/xgoduck_env
ENV PATH="/opt/xgoduck_env/bin:${PATH}"
RUN pip install --no-cache-dir \
    mujoco==3.10.0 onnxruntime==1.24.4 numpy==2.4.1 \
    scipy==1.17.0 colorama==0.4.6 pillow==13.0.0

COPY ros2_ws/src/xgoduck/xgoduck_sim /opt/xgoduck_ws/src/xgoduck_sim
COPY ros2_ws/src/xgoduck/xgoduck_description /opt/xgoduck_ws/src/xgoduck_description
COPY robots/xgoduck/sources.lock.json /opt/xgoduck_inputs/robots/xgoduck/sources.lock.json
COPY robots/xgoduck/simulation/mujoco/lab_scene.json /opt/xgoduck_inputs/robots/xgoduck/simulation/mujoco/lab_scene.json
COPY reference/xgoduck/xgoduck_rl/src/mjlab_microduck/robot/xgoduck/ /opt/xgoduck_inputs/reference/xgoduck/xgoduck_rl/src/mjlab_microduck/robot/xgoduck/
COPY reference/xgoduck/xgoduck_rl/LICENSE /opt/xgoduck_inputs/reference/xgoduck/xgoduck_rl/LICENSE
WORKDIR /opt/xgoduck_ws
RUN . /opt/ros/jazzy/setup.sh && python -m colcon build --packages-up-to xgoduck_sim \
    --cmake-args -DXGODUCK_REPO_ROOT=/opt/xgoduck_inputs

ENV MUJOCO_GL=egl \
    __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/50_mesa.json \
    MESA_SHADER_CACHE_DIR=/tmp/xgoduck-mesa \
    LP_NUM_THREADS=4 \
    PYTHONDONTWRITEBYTECODE=1 \
    ROS_DOMAIN_ID=82 \
    ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    ROS2CLI_NO_DAEMON=1
COPY robots/xgoduck/simulation/ros2/entrypoint.sh /xgoduck_entrypoint.sh
ENTRYPOINT ["/bin/bash", "/xgoduck_entrypoint.sh"]
CMD ["ros2", "launch", "xgoduck_sim", "mujoco_sim.launch.py", "web_host:=0.0.0.0"]
