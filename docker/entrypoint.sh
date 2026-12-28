#!/bin/bash
# Source ROS (and the workspace, once built) for every command run in the container.
set -e
source /opt/ros/jazzy/setup.bash
if [ -f /root/ramp_ws/install/setup.bash ]; then
  source /root/ramp_ws/install/setup.bash
fi
exec "$@"
