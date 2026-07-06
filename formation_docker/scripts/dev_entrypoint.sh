#!/bin/bash
set -e

ROS_DISTRO="${ROS_DISTRO:-humble}"
source "/opt/ros/${ROS_DISTRO}/setup.bash"

if [ -f /opt/ros2_ws/install/setup.bash ]; then
    source /opt/ros2_ws/install/setup.bash
fi

if [ -f /opt/PX4-Autopilot/Tools/setup_gazebo.bash ]; then
    # only present in the `sitl` image
    source /opt/PX4-Autopilot/Tools/setup_gazebo.bash \
        /opt/PX4-Autopilot /opt/PX4-Autopilot/build/px4_sitl_default || true
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"

exec "$@"
