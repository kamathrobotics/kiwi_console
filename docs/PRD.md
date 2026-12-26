# Kiwi Console: product requirements

## Problem
Driving and watching Kiwi needs a gamepad paired to the robot, plus Foxglove or RViz on a desktop.
Kiwi Console is one browser page that does the daily job from a Steam Deck or a laptop.

## Users and devices
- One operator, the robot owner.
- Steam Deck: 1280×800, 7", touch and built-in gamepad. This is the primary layout.
- Laptop browser: mouse and keyboard, same page.

## Connection
Browser → WebSocket → `rmw_zenohd` on Kiwi → ROS 2 graph (`rmw_zenoh_cpp`, Lyrical). No bridge node.
Built on [zenoh-ros-web](https://github.com/Yadunund/zenoh-ros-web). Access is through the tailnet.

## Features
Taken from the live graph and the ros2-skill robot profile.

| # | Feature | ROS interface |
|---|---------|---------------|
| F1 | 3D / top-down view: map, robot model, scan, plan, costmaps, ToF, waypoints | `/map`, `/robot_description`, `/scan`, `/plan`, `/tf`, `/tof/pointcloud`, `/waypoint_markers` |
| F2 | Colour camera, in a box that can be minimized | `/gemini2/color/image_raw/compressed` |
| F3 | Holonomic teleop: gamepad, keyboard | `/cmd_vel_teleop` (TwistStamped) |
| F4 | E-stop with real state | `/emergency_stop` + `/emergency_stop/service_event` |
| F5 | Teleop / Navigate switch with real state | `/twist_switch` + service events |
| F6 | Tap-to-navigate, cancel | `/navigate_to_pose` action |
| F7 | Set initial pose (AMCL) | `/initialpose` |
| F8 | Waypoints: record, follow, clear | `/record_waypoint`, `/waypoint_follow`, `/reset_waypoints` |
| F9 | Save map, clear or reload map, map status | `/save_map`, `/clear_map`, `/map_status` |
| F11 | Switch between mapping and localization | `/localization` |
| F10 | Battery, speed, collision-monitor action | `/battery_state`, `/odometry/filtered`, `/collision_monitor_state` |

## Safety requirements (the robot has no hardware e-stop)
- S1 Gamepad input follows the robot's `base_teleop.yaml`. The keyboard drives only while a key is held.
- S2 Release, focus loss, hidden tab or disconnect stops the command stream and sends zero.
  The controller also stops by itself after 0.5 s without a command.
- S3 Speeds are clamped to 0.2 m/s and 0.8 rad/s.
- S4 E-stop is one tap to engage. A second press of the button or of Space releases it. The page never releases it by itself.
- S5 The page publishes only to `/cmd_vel_teleop`, so the twist switch and collision monitor stay in the path.
- S6 The page offers no way to disable the collision monitor.

## Out of scope (now)
Arm control, audio, recording, multi-robot, login.
The tailnet is the access control.

## Success
- Fits 1280×800 with no scrolling.
- Map, robot, camera and battery appear within 5 s of opening.
- An operator can drive, send a goal and e-stop without a terminal.
