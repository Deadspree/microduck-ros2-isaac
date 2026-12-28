# Reuse the already-tested lab GUI dependencies; only the viewer runs here.
FROM xgoduck-ros2:desktop
RUN apt-get update && apt-get install -y --no-install-recommends ros-jazzy-rqt-image-view \
    && rm -rf /var/lib/apt/lists/*
ENV ROS_DOMAIN_ID=83
CMD ["ros2", "run", "rqt_image_view", "rqt_image_view", "/xgoduck/tof/visualization"]
