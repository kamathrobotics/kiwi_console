#!/usr/bin/env bash
# Run on kiwi, at boot: the manager that starts and stops the robot stack from the browser.
# Anyone who can reach the router on port 7582 can use it.
set -eo pipefail
source /opt/ros/lyrical/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_LOG_DIR=/dev/shm/ros_log
exec python3 "$(dirname "$0")/stack.py"
