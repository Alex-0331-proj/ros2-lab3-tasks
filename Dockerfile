FROM ros:jazzy-ros-base
SHELL ["/bin/bash", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential python3-colcon-common-extensions python3-rosdep \
    ros-jazzy-behaviortree-cpp ros-jazzy-ros2-control \
    ros-jazzy-ros2controlcli ros-jazzy-ros2-controllers \
    python3-numpy python3-matplotlib && rm -rf /var/lib/apt/lists/*
COPY ros2_ws/src /ws/src
WORKDIR /ws
RUN source /opt/ros/jazzy/setup.bash && colcon build --symlink-install
COPY docker_entrypoint.sh /docker_entrypoint.sh
ENTRYPOINT ["/docker_entrypoint.sh"]
CMD ["bash"]
