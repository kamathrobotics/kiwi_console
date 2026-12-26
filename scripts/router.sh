#!/usr/bin/env bash
# Run on kiwi: a second Zenoh router that gives browsers a WebSocket endpoint on port 7582.
# It joins the system router on 7447 and listens only on the tailnet address and localhost.
# Anyone who can reach this port can drive the robot.
set -eo pipefail
source /opt/ros/lyrical/setup.bash
ip=$(tailscale ip -4 | head -1)
export ZENOH_CONFIG_OVERRIDE="listen/endpoints=[\"ws/${ip}:7582\",\"ws/127.0.0.1:7582\"];connect/endpoints=[\"tcp/127.0.0.1:7447\"];scouting/multicast/enabled=false"
exec ros2 run rmw_zenoh_cpp rmw_zenohd
