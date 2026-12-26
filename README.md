# Kiwi Console

A browser console for the Kiwi robot ([lekiwi_ros2](https://github.com/adityakamath/lekiwi_ros2)), built on
[zenoh-ros-web](https://github.com/Yadunund/zenoh-ros-web). Made for a Steam Deck (1280×800) and a laptop.

Plan and design: [PRD](docs/PRD.md) · [Design](docs/DESIGN.md) · [Roadmap](docs/ROADMAP.md)

> **Safety:** Kiwi has no hardware e-stop. The E-STOP button is a software service call. Keep the robot in sight.

## Run

The map buttons and the mode switch need the matching changes in `lekiwi_ros2` (`slam_swap.py`, `localization_monitor_node.py`).

On Kiwi, start the WebSocket router, then the bringup. On this robot, crontab also starts the router at boot:

```bash
ssh kiwi 'bash -s' < scripts/router.sh
```

```bash
ssh -t kiwi 'bash -ic "ros2 launch lekiwi_bringup lekiwi.launch.py"'
```

On the laptop:

```bash
npm install
```

```bash
npm run dev
```

Open <http://localhost:5173>. The page connects to `ws://kiwi:7582`. In an app window, open `/shell.html`: the full screen then stays when the page reloads.
While connected, a pill in the top bar shows the address. Tap it for **Disconnect**, which closes the link until you press
**Connect**. It does not cancel a Nav2 goal, and **E-STOP** is off while disconnected.

The 3D view fills the screen. The **View** card has **Follow**, **Top view**, and these checkboxes: **LiDAR**, **ToF**, **Depth**, **RGBD**, **Map** and **Costmaps**. Waypoints and the target always show. **Connect**, **Disconnect** and a new stack keep your angle and zoom, seen from the robot; a refresh by hand opens the default view. While **Follow** is on, you can turn, pan and zoom the view. 1.5 s after you let go, the view glides back to the robot and follows it at your zoom and angle.
**Goal** (in **Navigate**) and **Initial pose** (on the **Map** card, with AMCL only) work as in RViz: press on the map and drag to set the heading.
**Depth** and **RGBD** draw the camera points; one clears the other. **Depth**
colours them by distance, **RGBD** gives them the camera colours. The **Image** box shows the camera; minimize it to stop the stream. A hidden tab or window stops the camera, depth, 3D view and velocity streams until you return. **Costmaps** shows the global and local costmaps and the keep-out zones. It is ticked in Navigate and unticked in Teleop, and you can change it in either mode. The page reads compressed data only. With
`pointcloud:=true` it shows the robot's Cloudini cloud (needs `ros-lyrical-cloudini-ros` on the robot). Without it,
the browser builds the points from the compressed depth.

### Steam Deck

Serve the build on the laptop's tailnet address:

```bash
npm run build && npx vite preview --host "$(tailscale ip -4)" --port 5173
```

For the Deck, start the server with `npm run dev -- --host`. On the Deck, open
`http://<laptop tailnet IP>:5173/?router=ws://<laptop tailnet IP>:5173/robot` in Chrome; the laptop passes
`/robot` on to Kiwi. In desktop mode, set the
controller layout to a gamepad template so that the page receives gamepad input.

## Simulation

When no router answers, or after **Disconnect**, the page simulates Kiwi with MuJoCo in the browser, in the `arena` scene of `lekiwi_mujoco`. It has the E-stop, the LiDAR, the ToF imager (it faces up, so the open arena gives it nothing), the camera (colour and depth) and the gamepad (sticks with L1).

**Navigate** works too. Real Nav2 cannot run in a browser, so `src/sim/nav.ts` and `src/sim/mppi.ts` copy what Kiwi's stack does, with the values of its `nav2.yaml`:

- A map built from the LiDAR, **Save map**, **Clear map**, and the switch between mapping and localization
- Costmaps with Nav2's inflation, A* like `SmacPlanner2D`, and an MPPI controller
- The default behaviour tree's recoveries (clear, spin, wait, back up), the velocity smoother and the collision monitor (R1 or **O** holds it off)
- Goals, waypoints that loop, and **Send target**

It is a copy, not Nav2. The pose is the true one, so there is no scan matching or localization error, and **Initial pose** changes nothing. There are no keep-out or speed zones. Do not use it to tune the real robot. The battery stays greyed out.

A robot that was not reachable replaces the simulation as soon as its router answers.

`public/sim/` holds the model that `lekiwi_mujoco.build_mujoco_models --scene arena` writes (mesh paths cut to file names) and the robot description that its `expand_urdf` gives (without `ros2_control`). Make both again when the robot's description changes.

## Controls

The **Controls** button in the top bar lists the Steam Deck mapping and the keys. The Deck mapping is the
robot's own (`base_teleop.yaml`). Tap a key to change it; the browser keeps your choice. Keys and Deck buttons
call the same services, so a stop engaged by one is released by the other.

Full stick or a held key gives the base limits from `base_teleop.yaml` on the robot: 0.2 m/s and 0.8 rad/s.
The page holds a copy of these two numbers in `src/drive.ts`.

In **Teleop** the sticks and keys drive the robot. In **Navigate** they move the `nav2_target` frame, and the robot
drives there only when you send it. Switching to Teleop cancels the navigation goal.

**Gamepad:** the page does not act on the buttons itself. It publishes `sensor_msgs/Joy`, so the bindings in
`base_teleop.yaml` on the robot apply. It stays quiet while another node (the Deck's `joy_node`) sends `/joy`.
To try a gamepad without moving the robot, add `?joy_topic=/kiwi_console/joy_test`.

**Mapping / localization:** **Map** / **Localize** at the bottom left (key `L`) swaps slam_toolbox between mapping and
localization on one map, through the robot's `/localization` service. R5 does the same, but only through the
Deck's `joy_node`: a browser does not see the back paddles.

**Move the view:** drag with two fingers on a touchscreen, and pinch to zoom. With a mouse, drag with the right button. On a Mac trackpad, click with two fingers and drag; two fingers without a click zoom. A plain drag turns the camera.

**The page follows the launch:** it shows only what the running stack offers. For example, without a LiDAR there is no **Navigate** panel or Map card. With `depth_costmap:=true` or `ceiling_costmap:=true`, **View** offers **Depth map** and **Ceiling map**.

**Namespaces:** for `lekiwi.launch.py namespace:=robot1`, the page finds `robot1` by itself. With more than one robot in the graph, choose one in the header list. `?ns=robot1` also works.

**Photos, video and map files:** the icons on the **Camera** card take a picture or record a video, and the arrow on the **Map** card downloads the map (PGM, YAML and PNG in a zip). The browser makes these files; nothing is stored on the robot.

**Localization state:** while localizing, the label on the Map card says **Localizing** (amber), **Localized** (green) or **Localization lost** (red). It comes from `/localization_state`, which `localization_monitor_node` in `lekiwi_ros2` publishes: it counts how much of each LiDAR scan lands on a wall of the map at the pose TF gives. A much changed room also reads as lost. Without that node the label stays on **Localizing**.

**AMCL:** its map is fixed, so the **Map / Localize** selector, **Save map** and **Clear map** are hidden. The state label and the map download still work.

**Maps:** **Save map** saves over the current map, or makes a new one if there is none. It works while mapping only, and is greyed out while localizing. The switch to Localization saves first. The line in the header says what happened.

**Clear map / Reload map:** while mapping, **Clear map** starts an empty map; saved files stay. While localizing, **Reload map** drops the recent scans and loads the saved map again.

## Develop

```bash
npm test && npm run typecheck && npm run build
```

Live checks against the robot (neither moves it):

```bash
node test/live-phase1.ts ws://kiwi:7582
```

```bash
node test/live-nav.ts ws://kiwi:7582
```

`?teleop_topic=/kiwi_console/test_cmd` sends the drive commands to a topic that no motor node reads.

Meshes in `public/share/` are reduced copies of the `lekiwi_description` meshes (Apache-2.0):

```bash
python3 scripts/decimate.py <lekiwi_ros2>/lekiwi_description/meshes public/share/lekiwi_description/meshes
```

## Deploy

Cloudflare builds and deploys the `main` branch as a Worker with static assets
(`wrangler.jsonc`): build command `npm run build`, deploy command `npx wrangler deploy`.

## Start and stop the robot stack

With [ros2_launch_manager](https://github.com/adityakamath/ros2_launch_manager) on the robot, the page has a mode menu (mapping or AMCL), a map menu and a **Start stack / Stop stack** button. It asks before each action, stops the robot before it ends the launch, and asks you to stop the stack when the battery gets low or critical.

Run the manager on the robot with Kiwi's configuration:

```bash
ros2 run ros2_launch_manager manager --ros-args --params-file scripts/launch_manager.yaml
```

Everyone who can reach the router can start and stop it.

## References

- [zenoh-ros-web](https://github.com/Yadunund/zenoh-ros-web) by [Yadunund](https://github.com/Yadunund): the library this console is built on (Apache-2.0)
- [lekiwi_ros2](https://github.com/adityakamath/lekiwi_ros2): the robot's ROS 2 stack
- [rmw_zenoh](https://github.com/ros2/rmw_zenoh): the ROS 2 middleware the page talks to
- [MuJoCo](https://mujoco.org/): the physics of the simulated robot
- [Cloudini](https://github.com/facontidavide/cloudini): point cloud compression

## License

[Apache-2.0](LICENSE). The meshes in `public/share/` are reduced copies from
[lekiwi_ros2](https://github.com/adityakamath/lekiwi_ros2), and `src/vendor/` holds the
[Cloudini](https://github.com/facontidavide/cloudini) decoder; both are Apache-2.0.
