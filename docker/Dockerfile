# RAMP-360 development image: ROS 2 Jazzy + Gazebo Harmonic + Nav2 + MoveIt 2 (Ubuntu 24.04).
#
#   docker build -f docker/Dockerfile -t ramp360:jazzy .
#
# For a reproducible image, pin the base by digest (docker images --digests) and/or point
# apt at a dated ROS snapshot (http://snapshots.ros.org/jazzy/<date>/ubuntu) - see docker/README.md.
FROM osrf/ros:jazzy-desktop-full

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz \
      ros-jazzy-gz-ros2-control \
      ros-jazzy-ros2-control \
      ros-jazzy-ros2-controllers \
      ros-jazzy-ros2controlcli \
      ros-jazzy-navigation2 \
      ros-jazzy-nav2-bringup \
      ros-jazzy-nav2-simple-commander \
      ros-jazzy-moveit \
      ros-jazzy-robot-localization \
      ros-jazzy-behaviortree-cpp \
      ros-jazzy-ur-description \
      ros-jazzy-xacro \
      ros-jazzy-joint-state-publisher-gui \
      libeigen3-dev libyaml-cpp-dev libgtest-dev \
      python3-colcon-common-extensions python3-rosdep \
      python3-numpy python3-pandas python3-matplotlib python3-yaml python3-pil \
      git less nano \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /root/ramp_ws
RUN echo 'source /opt/ros/jazzy/setup.bash' >> /root/.bashrc \
 && echo '[ -f /root/ramp_ws/install/setup.bash ] && source /root/ramp_ws/install/setup.bash' >> /root/.bashrc

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["sleep", "infinity"]
