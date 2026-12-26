// The simulated Kiwi on an in-page bus: it publishes what the real robot does, for the sensors it has.
import { createNode, QoS } from 'zenoh-ros-web/ros';
import { LIMITS } from '../drive.ts';
import { COLOR_TOPIC, DEPTH_TOPIC } from '../stack.ts';
import { createMap, createNavigator, GRID, monitor, published, scanPoints, type Point, type Pose, type Twist } from './nav.ts';
import { createBus } from './bus.ts';
import { HEIGHT, WIDTH } from './camera.ts';
import type { FromWorker, ToWorker } from './worker.ts';

const stamp = () => {
  const now = Date.now();
  return { sec: Math.floor(now / 1000), nanosec: (now % 1000) * 1e6 };
};
const header = (frame_id: string) => ({ stamp: stamp(), frame_id });

/** A transform as TF sends it, from URDF's fixed-axis roll, pitch, yaw. */
function transform(parent: string, child: string, [x, y, z]: number[], [roll, pitch, yaw]: number[]) {
  const [cr, sr] = [Math.cos(roll! / 2), Math.sin(roll! / 2)];
  const [cp, sp] = [Math.cos(pitch! / 2), Math.sin(pitch! / 2)];
  const [cy, sy] = [Math.cos(yaw! / 2), Math.sin(yaw! / 2)];
  return {
    header: header(parent),
    child_frame_id: child,
    transform: {
      translation: { x: x!, y: y!, z: z! },
      rotation: { x: sr * cp * cy - cr * sp * sy, y: cr * sp * cy + sr * cp * sy, z: cr * cp * sy - sr * sp * cy, w: cr * cp * cy + sr * sp * sy },
    },
  };
}

/** The URDF's fixed joints, plus the camera's optical frame, which the camera driver adds on the robot. */
function staticTransforms(urdf: string) {
  const numbers = (text: string | null | undefined) => (text ?? '0 0 0').split(' ').map(Number);
  const joints = [...new DOMParser().parseFromString(urdf, 'text/xml').querySelectorAll('robot > joint[type="fixed"]')];
  return [
    ...joints.map((joint) => {
      const origin = joint.querySelector('origin');
      return transform(joint.querySelector('parent')!.getAttribute('link')!, joint.querySelector('child')!.getAttribute('link')!,
        numbers(origin?.getAttribute('xyz')), numbers(origin?.getAttribute('rpy')));
    }),
    transform('gemini2_link', 'gemini2_color_optical_frame', [0, 0, 0], [-Math.PI / 2, 0, -Math.PI / 2]),
  ];
}

/** The SetBool states the page reads, as the robot's services would report them. */
export type Toggles = Record<'emergency_stop' | 'twist_switch' | 'waypoint_follow', boolean>;
const HALT: Twist = { vx: 0, vy: 0, wz: 0 };

export async function startSim(teleopTopic: string, onError: (message: string) => void) {
  const transport = createBus();
  const node = createNode(transport(), { name: 'kiwi_sim' });
  const publisher = (topic: string, type: string, qos = {}) => node.createPublisher(topic, type, { qos });
  node.context.registerMessage('nav2_msgs/msg/CollisionMonitorState', 'uint8 action_type\nstring polygon_name');

  const response = await fetch(new URL('sim/kiwi.urdf', document.baseURI));
  if (!response.ok) throw new Error(`the robot description is missing: ${response.status}`);
  const urdf = await response.text();
  publisher('/robot_description', 'std_msgs/msg/String', QoS.transientLocal).publish({ data: urdf });
  // The simulation knows where it is: the odometry frame is the map frame.
  publisher('/tf_static', 'tf2_msgs/msg/TFMessage', QoS.staticTransforms).publish({ transforms: [...staticTransforms(urdf), transform('map', 'odom', [0, 0, 0], [0, 0, 0])] });
  const tf = publisher('/tf', 'tf2_msgs/msg/TFMessage');
  const joints = publisher('/joint_states', 'sensor_msgs/msg/JointState');
  const odometry = publisher('/odometry/filtered', 'nav_msgs/msg/Odometry');
  const scan = publisher('/scan', 'sensor_msgs/msg/LaserScan');
  const tof = publisher('/tof/pointcloud', 'sensor_msgs/msg/PointCloud2');
  // The camera's topics appear with its first picture, and so do the page's camera controls.
  let pictures: ((color: Uint8Array, depth: Uint8Array, k: number[]) => void) | undefined;
  const camera = () => {
    const color = publisher(COLOR_TOPIC, 'sensor_msgs/msg/CompressedImage');
    const depth = publisher(DEPTH_TOPIC, 'sensor_msgs/msg/CompressedImage');
    const info = publisher('/gemini2/depth/camera_info', 'sensor_msgs/msg/CameraInfo');
    return (jpeg: Uint8Array, png: Uint8Array, k: number[]) => {
      const head = header('gemini2_color_optical_frame');
      info.publish({ header: head, width: WIDTH, height: HEIGHT, k });
      color.publish({ header: head, format: 'jpeg', data: jpeg });
      depth.publish({ header: head, format: '16UC1; compressedDepth png', data: png });
    };
  };

  const toggles: Toggles = { emergency_stop: false, twist_switch: false, waypoint_follow: false };
  let pose: Pose = { x: 0, y: 0, yaw: 0 };
  /** Where Navigate's "Send target" goes; in Teleop it rides on the robot. */
  let target: Pose = { ...pose };
  const mapper = createMap();
  /** slam_toolbox's localisation mode: the saved map, frozen. */
  let localizing: Int8Array | undefined;
  let initialPose: { close(): void } | undefined;
  const navigator = createNavigator(() => localizing ?? mapper.cells());
  let points: Point[] = [];
  /** R1: collision_toggle_node switches the monitor's polygon off while it is held. */
  let monitorOff = false;
  /** waypoint_recorder_node: loops over the list, and drops a waypoint after 5 failures. */
  const waypoints: Pose[] = [];
  let index = 0;
  let failures = 0;

  const map = publisher('/map', 'nav_msgs/msg/OccupancyGrid', QoS.transientLocal);
  const globalCostmap = publisher('/global_costmap/costmap', 'nav_msgs/msg/OccupancyGrid', QoS.transientLocal);
  const localCostmap = publisher('/local_costmap/costmap', 'nav_msgs/msg/OccupancyGrid', QoS.transientLocal);
  const route = publisher('/plan', 'nav_msgs/msg/Path');
  const markers = publisher('/waypoint_markers', 'visualization_msgs/msg/MarkerArray', QoS.transientLocal);
  const status = publisher('/map_status', 'std_msgs/msg/String', QoS.transientLocal);
  const fix = publisher('/localization_state', 'std_msgs/msg/String', QoS.transientLocal);
  const monitorState = publisher('/collision_monitor_state', 'nav2_msgs/msg/CollisionMonitorState');
  const targetStatus = publisher('/nav2_target_goal_status', 'std_msgs/msg/String', QoS.transientLocal);

  /** A square of the grid as an OccupancyGrid: the whole map, or a window of it. */
  function grid(cells: Int8Array, x = 0, y = 0, width: number = GRID.size) {
    const data = new Int8Array(width * width);
    for (let j = 0; j < width; j++) data.set(cells.subarray((y + j) * GRID.size + x, (y + j) * GRID.size + x + width), j * width);
    const position = { x: GRID.origin + x * GRID.resolution, y: GRID.origin + y * GRID.resolution };
    return { header: header('map'), info: { resolution: GRID.resolution, width, height: width, origin: { position, orientation: { w: 1 } } }, data };
  }

  function showWaypoints() {
    markers.publish({
      markers: [
        { header: header('map'), action: 3 },
        ...waypoints.map(({ x, y, yaw }, id) => ({
          header: header('map'), ns: 'waypoints', id, type: 0, action: 0,
          pose: { position: { x, y, z: 0.05 }, orientation: { z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) } },
          scale: { x: 0.18, y: 0.04, z: 0.04 }, color: { r: 1, g: 0.48, b: 0.18, a: 1 },
        })),
      ],
    });
  }

  const MAP_KEY = 'sim-map';
  const stored = () => {
    const text = localStorage.getItem(MAP_KEY);
    return text ? Int8Array.from(JSON.parse(text) as number[]) : undefined;
  };
  const say = (text: string) => {
    status.publish({ data: text });
    return text;
  };
  const saveMap = () => localStorage.setItem(MAP_KEY, JSON.stringify([...mapper.cells()]));

  function stopDriving() {
    toggles.waypoint_follow = false;
    navigator.cancel();
  }

  function ready() {
    if (!points.length) throw new Error('the simulation is still starting');
    if (toggles.emergency_stop) throw new Error('release the e-stop first');
    return navigator;
  }

  function patrol() {
    if (!toggles.waypoint_follow) return;
    ready().goTo(waypoints[index]!, (result) => {
      // Cancelled: a stop, or the operator's own goal, after which the patrol resumes.
      if (result === 5) return;
      if (result === 4) [index, failures] = [index + 1, 0];
      else if (++failures >= 5) {
        waypoints.splice(index, 1);
        failures = 0;
        showWaypoints();
      }
      if (!waypoints.length) return void (toggles.waypoint_follow = false);
      index %= waypoints.length;
      setTimeout(patrol, 100);
    });
  }

  /** The operator's own goal. A patrol waits for it, then goes on. */
  function goTo(goal: Pose, done: (status: number) => void) {
    ready().goTo(goal, (result) => {
      done(result);
      if (result !== 5 && toggles.waypoint_follow) setTimeout(patrol, 100);
    });
  }

  function setBool(service: string, data: boolean): string {
    if (service === 'emergency_stop' || service === 'twist_switch') {
      if (service === 'twist_switch' && data && !toggles.twist_switch) target = { ...pose };
      toggles[service] = data;
      if (service === 'emergency_stop' ? data : !data) stopDriving();
      send({ command: HALT });
    } else if (service === 'waypoint_follow') {
      if (!data) stopDriving();
      else if (!waypoints.length) throw new Error('record a waypoint first');
      else if (!toggles.waypoint_follow) {
        ready();
        toggles.waypoint_follow = true;
        index = failures = 0;
        patrol();
      }
    } else if (service === 'record_waypoint') {
      waypoints.push({ ...pose });
      showWaypoints();
    } else if (service === 'reset_waypoints') {
      if (toggles.waypoint_follow) stopDriving();
      waypoints.length = 0;
      showWaypoints();
    } else if (service === 'nav2_send_goal') {
      goTo({ ...target }, (result) => targetStatus.publish({ data: result === 4 ? 'succeeded' : result === 5 ? 'canceled' : 'aborted' }));
      targetStatus.publish({ data: 'active' });
    } else if (service === 'save_map') {
      if (localizing) throw new Error('switch to mapping to save the map');
      saveMap();
      return say('Mapping · map saved');
    } else if (service === 'localization') {
      stopDriving();
      if (data) {
        saveMap();
        localizing = stored();
        // A localiser listens for a pose estimate: that is how the page knows the mode.
        initialPose = node.createSubscription('/initialpose', 'geometry_msgs/msg/PoseWithCovarianceStamped', () => {
          // The simulation's localiser already has the true pose.
          navigator.clear();
          say('Localization · pose set');
        });
      } else {
        localizing = undefined;
        initialPose?.close();
      }
      navigator.clear();
      // The pose here is the true one: it only takes the localiser a moment.
      fix.publish({ data: data ? 'localizing' : 'mapping' });
      if (data) setTimeout(() => localizing && fix.publish({ data: 'localized' }), 1000);
      return say(data ? 'Localization · saved map' : 'Mapping · continuing the saved map');
    } else throw new Error(`/${service} is not simulated`);
    return '';
  }

  /** /clear_map: a new map, or in localisation the saved one again. */
  function clearMap(): string {
    stopDriving();
    navigator.clear();
    if (localizing) {
      localizing = stored();
      return say('Localization · map reloaded');
    }
    mapper.clear();
    return say('Mapping · map cleared');
  }

  /** The twist switch's output passes the collision monitor on its way to the wheels. */
  let acting = 0;
  function drive(command: Twist) {
    const safe = monitorOff ? { command, action: 0 as const } : monitor(command, points);
    if (safe.action !== acting) monitorState.publish({ action_type: (acting = safe.action), polygon_name: 'FootprintApproach' });
    send({ command: safe.command });
  }

  /** The operator's sticks or keys: they drive in Teleop, and move the target in Navigate. */
  let moved = 0;
  function operate({ vx, vy, wz }: Twist) {
    const now = performance.now();
    const seconds = Math.min((now - moved) / 1000, 0.1);
    moved = now;
    if (toggles.emergency_stop) return;
    if (!toggles.twist_switch) return drive({ vx, vy, wz });
    const [cos, sin] = [Math.cos(target.yaw), Math.sin(target.yaw)];
    // nav2_target.yaml: translation_scale and rotation_scale are 2.
    const dt = 2 * seconds;
    target = { x: target.x + (cos * vx - sin * vy) * dt, y: target.y + (sin * vx + cos * vy) * dt, yaw: target.yaw + wz * dt };
  }

  const worker = new Worker(new URL('./worker.ts', import.meta.url), { type: 'module' });
  const send = (message: ToWorker) => worker.postMessage(message);
  worker.onerror = (e) => onError(e.message || 'the simulation did not start');
  worker.onmessage = ({ data }: MessageEvent<FromWorker>) => {
    if ('state' in data) {
      const { x, y, yaw, velocity, wheels } = data.state;
      pose = { x, y, yaw };
      const move = transform('odom', 'base_footprint', [x, y, 0], [0, 0, yaw]);
      const goal = toggles.twist_switch
        ? transform('map', 'nav2_target', [target.x, target.y, 0], [0, 0, target.yaw])
        : transform('base_footprint', 'nav2_target', [0, 0, 0], [0, 0, 0]);
      tf.publish({ transforms: [move, goal] });
      joints.publish({ header: header(''), name: ['left_wheel_joint', 'back_wheel_joint', 'right_wheel_joint'], position: wheels });
      odometry.publish({
        header: header('odom'),
        child_frame_id: 'base_footprint',
        pose: { pose: { position: move.transform.translation, orientation: move.transform.rotation } },
        twist: { twist: { linear: { x: velocity.x, y: velocity.y }, angular: { z: velocity.wz } } },
      });
    } else if ('scan' in data) {
      const step = (2 * Math.PI) / data.scan.length;
      points = scanPoints(data.scan);
      if (!localizing) mapper.add(pose, points);
      navigator.observe(pose, points);
      scan.publish({ header: header('laser_frame'), angle_max: 2 * Math.PI - step, angle_increment: step, range_min: 0.02, range_max: 12, ranges: data.scan });
    } else if ('tof' in data) {
      const count = data.tof.length / 3;
      tof.publish({
        header: header('tof_frame'),
        height: 1,
        width: count,
        fields: ['x', 'y', 'z'].map((name, i) => ({ name, offset: 4 * i, datatype: 7, count: 1 })),
        point_step: 12,
        row_step: 12 * count,
        data: new Uint8Array(data.tof.buffer),
        is_dense: true,
      });
    } else if ('color' in data) (pictures ??= camera())(data.color, data.depth, data.k);
    else onError(data.error);
  };
  send({ base: document.baseURI });
  document.addEventListener('visibilitychange', () => send({ active: !document.hidden }));

  node.createSubscription<{ twist: { linear: { x: number; y: number }; angular: { z: number } } }>(teleopTopic, 'geometry_msgs/msg/TwistStamped', ({ twist }) =>
    operate({ vx: twist.linear.x, vy: twist.linear.y, wz: twist.angular.z }));

  // The gamepad reaches the robot as /joy: sticks with L1 held, and the buttons of keys.ts.
  const presses: Record<number, () => unknown> = {
    0: () => setBool('waypoint_follow', !toggles.waypoint_follow),
    1: () => setBool('emergency_stop', !toggles.emergency_stop),
    2: () => setBool('twist_switch', !toggles.twist_switch),
    3: () => setBool('record_waypoint', true),
    8: () => setBool('nav2_send_goal', true),
    11: () => setBool('reset_waypoints', true),
    14: () => setBool('localization', !localizing),
    15: () => setBool('save_map', true),
  };
  let held: ArrayLike<number> = [];
  node.createSubscription<{ axes: ArrayLike<number>; buttons: ArrayLike<number> }>('/joy', 'sensor_msgs/msg/Joy', ({ axes, buttons }) => {
    monitorOff = !!buttons[10];
    for (const [i, press] of Object.entries(presses)) {
      if (!buttons[Number(i)] || held[Number(i)]) continue;
      try {
        press();
      } catch (error) {
        console.warn(error);
      }
    }
    if (buttons[9]) operate({ vx: axes[1]! * LIMITS.linear, vy: axes[0]! * LIMITS.linear, wz: axes[2]! * LIMITS.angular });
    else if (held[9]) operate(HALT);
    held = Array.from(buttons);
  });

  // The navigator runs at the controller's 10 Hz, and drives while the twist switch gives it the wheels.
  setInterval(() => {
    if (document.hidden || !points.length || toggles.emergency_stop) return;
    const command = navigator.step(pose, performance.now() / 1000);
    if (!toggles.twist_switch) return;
    drive(command);
    route.publish({ header: header('map'), poses: navigator.path.map(([x, y]) => ({ header: header('map'), pose: { position: { x, y }, orientation: { w: 1 } } })) });
  }, 100);
  // Costmaps and map, at their publish rates.
  let ticks = 0;
  setInterval(() => {
    if (document.hidden || !points.length) return;
    const { local, global } = navigator.costmaps();
    globalCostmap.publish(grid(published(global)));
    const window = 80;
    const corner = (v: number) => Math.max(0, Math.min(GRID.size - window, Math.floor((v - GRID.origin) / GRID.resolution) - window / 2));
    localCostmap.publish(grid(published(local), corner(pose.x), corner(pose.y), window));
    // map_update_interval: 2 s.
    if (ticks++ % 2 === 0) map.publish(grid(localizing ?? mapper.cells()));
  }, 1000);
  say('Mapping · simulated');

  return {
    transport: transport(),
    toggles,
    setBool,
    clearMap,
    goTo,
    cancel: () => navigator.cancel(),
    get navigating() {
      return navigator.active;
    },
  };
}
