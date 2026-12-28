FROM xgoduck-ros2:sim

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-rviz2 ros-jazzy-rqt-graph \
    xvfb x11vnc xauth x11-utils xterm openbox mesa-utils tigervnc-tools \
    && rm -rf /var/lib/apt/lists/*
COPY robots/xgoduck/simulation/ros2/desktop_entrypoint.sh /xgoduck_desktop.sh
ENV DISPLAY=:99 \
    XAUTHORITY=/tmp/xgoduck-display-auth \
    LIBGL_ALWAYS_SOFTWARE=1 \
    QT_X11_NO_MITSHM=1 \
    XDG_RUNTIME_DIR=/tmp/xgoduck-runtime
CMD ["/bin/bash", "/xgoduck_desktop.sh"]
