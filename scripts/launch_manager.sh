#!/usr/bin/env bash
# Run on the robot, at boot: ros2_launch_manager, which starts and stops the robot stack.
# It has no authentication: anyone who can reach the router can use it.
set -eo pipefail
source /opt/ros/lyrical/setup.bash
source "$HOME/ros2_ws/install/local_setup.bash"
export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_LOG_DIR=/dev/shm/ros_log
exec ros2 run ros2_launch_manager manager --ros-args --params-file "$(dirname "$0")/launch_manager.yaml"
