import type { Scan } from './state.ts';
// Everything that talks to ROS: one session, one node, and only Kiwi's own interfaces.
import { keepView } from './view.ts';
import { Session, type Transport } from 'zenoh-ros-web/zenoh';
import type { Joy } from './joy.ts';
import { createNode, QoS, type GoalHandle, type Node } from 'zenoh-ros-web/ros';
import { registerNav2Definitions } from 'zenoh-ros-web/nav2';
import type { Intrinsics } from './depth.ts';
import type { Twist } from './drive.ts';
import { toggleTracker, type SetBoolEvent, type Manager, readManager } from './state.ts';
import { COLOR_TOPIC, features, type GraphView } from './stack.ts';
import { frame, namespace, pick, robotsIn, setNamespace, topic } from './ns.ts';

export type Toggle = 'emergency_stop' | 'twist_switch' | 'waypoint_follow';

export interface Telemetry {
  /** The launch manager's last report, and when it arrived. */
  stack?: Manager & { at: number };
  battery?: { percentage: number; voltage: number; charging: boolean };
  /** Measured body velocity: m/s and rad/s. */
  velocity?: { x: number; y: number; wz: number };
  /** nav2_msgs/CollisionMonitorState action_type: 0 none, 1 stop, 2 slow, 3 approach, 4 limit. */
  monitor?: number;
  /** The latest LiDAR scan: says where the collision monitor's reason is. */
  scan?: Scan;
  /** nav2_target_node's report on the goal it sent: idle, sending, active, succeeded, ... */
  targetGoal?: string;
  /** The robot's own words for the mode, the current map and what last happened to it. */
  /** Unset until the robot reports it: the page never guesses a toggle. */
  toggles: Partial<Record<Toggle, boolean>>;
  /** The robot's own judgement from a resting current. Holds under load, where the battery status flickers. */
  plugged?: boolean;
}

export interface Pose2d { x: number; y: number; yaw: number }

/** The robot at a router address, or the simulated one on its own transport. */
export async function connect(target: string | (Transport & { readonly isOpen: boolean }), teleopTopic: () => string, joyTopic: () => string, onChange: () => void) {
  const session = typeof target === 'string' ? await Session.open(target, { connectTimeoutMs: 5000 }) : target;
  const node: Node = createNode(session, { name: 'kiwi_console' });
  node.context.registerService('std_srvs/srv/SetBool', 'bool data\n---\nbool success\nstring message');
  node.context.registerService('std_srvs/srv/Trigger', '---\nbool success\nstring message');
  registerNav2Definitions(node);

  // Which robot, before any name is used. `?ns=` wins over the saved choice. The simulation has none.
  const real = typeof target === 'string';
  const chosen = () => new URLSearchParams(location.search).get('ns') ?? localStorage.getItem('ns');
  const robots = () => robotsIn(node.graph.services().map((s) => s.name));
  await node.graph.ready;
  setNamespace(real ? pick(robots(), chosen()) : '');

  const telemetry: Telemetry = { toggles: {} };

  node.createSubscription(topic('/battery_state'), 'sensor_msgs/msg/BatteryState', (m) => {
    telemetry.battery = { percentage: m.percentage, voltage: m.voltage, charging: m.power_supply_status === 1 };
    onChange();
  });
  node.createSubscription<Scan>(topic('/scan'), 'sensor_msgs/msg/LaserScan', (m) => {
    telemetry.scan = m;
  }, { qos: { reliability: 'best_effort', durability: 'volatile', history: 'keep_last', depth: 1 } });
  node.createSubscription<{ action_type: number }>(topic('/collision_monitor_state'), 'nav2_msgs/msg/CollisionMonitorState', (m) => {
    telemetry.monitor = m.action_type;
    onChange();
  });
  for (const name of ['emergency_stop', 'twist_switch', 'waypoint_follow', 'charger_connected'] as const) {
    const track = toggleTracker();
    const follow = (event: SetBoolEvent) => {
      const state = track(event);
      if (state === undefined) return;
      if (name === 'charger_connected') telemetry.plugged = state;
      else telemetry.toggles[name] = state;
      onChange();
    };
    // The stack remaps `_service_event` to a visible name; builds without the remap keep the hidden one.
    for (const leaf of ['_service_event', 'service_event']) {
      node.createSubscription<SetBoolEvent>(topic(`/${name}/${leaf}`), 'std_srvs/srv/SetBool_Event', follow, {
        qos: { ...QoS.transientLocal, depth: 2 },
      });
    }
  }

  node.createSubscription<{ data: string }>(topic('/nav2_target_goal_status'), 'std_msgs/msg/String', (m) => {
    telemetry.targetGoal = m.data;
    onChange();
  }, { qos: QoS.transientLocal });

  // A zero id and stamp cancel every navigate_to_pose goal, including ones the page did not send.
  const cancelAll = node.createClient<object, object>(topic('/navigate_to_pose/_action/cancel_goal'), 'action_msgs/srv/CancelGoal');


  /** What is running now. */
  function stack(): GraphView {
    const { graph } = node;
    const topics = graph.topics();
    return {
      published: new Set(topics.filter((t) => t.publishers > 0).map((t) => t.name)),
      subscribed: new Set(topics.filter((t) => graph.subscriptions(t.name).some((s) => !s.local)).map((t) => t.name)),
      services: new Set(graph.services().map((s) => s.name)),
      actions: new Set(graph.actions().filter((a) => a.servers > 0).map((a) => a.name)),
    };
  }

  let odometry: { close(): void } | undefined;
  /** The velocity readout: the busiest state topic, so only a visible page reads it. */
  function watchOdometry(on: boolean) {
    if (on === !!odometry) return;
    if (on) {
      odometry = node.createSubscription(topic('/odometry/filtered'), 'nav_msgs/msg/Odometry', (m) => {
        const { linear, angular } = m.twist.twist;
        telemetry.velocity = { x: linear.x, y: linear.y, wz: angular.z };
        onChange();
      });
    } else {
      odometry!.close();
      odometry = undefined;
      delete telemetry.velocity;
    }
  }

  let color: { close(): void } | undefined;
  /** The camera image as the robot compresses it: one subscription for the whole page, closed without a listener. */
  function watchColor(listener?: (jpeg: Uint8Array<ArrayBuffer>, message: unknown) => void) {
    color?.close();
    color = listener && node.createSubscription<{ data: Uint8Array }>(topic(COLOR_TOPIC), 'sensor_msgs/msg/CompressedImage', (m) => {
      // The view into the receive buffer does not outlive the callback.
      const data = m.data.slice() as Uint8Array<ArrayBuffer>;
      listener(data, { ...m, data });
    }, { qos: QoS.sensorData });
  }

  const depthCamera = new Promise<Intrinsics>((resolve) => {
    // Needed once: close, so the Pi stops sending it.
    const info = node.createSubscription(topic('/gemini2/depth/camera_info'), 'sensor_msgs/msg/CameraInfo', (m) => {
      info.close();
      resolve({ fx: m.k[0]!, fy: m.k[4]!, cx: m.k[2]!, cy: m.k[5]! });
    }, { qos: QoS.sensorData });
  });

  const cmd = node.createPublisher(teleopTopic(), 'geometry_msgs/msg/TwistStamped');
  const joy = node.createPublisher(joyTopic(), 'sensor_msgs/msg/Joy');
  // When another node (the Deck's joy_node) last sent /joy. The page's own messages are marked.
  let serviceJoyAt = -Infinity;
  node.createSubscription<{ header: { frame_id: string } }>(topic('/joy'), 'sensor_msgs/msg/Joy', (m) => {
    if (m.header.frame_id !== 'kiwi_console') serviceJoyAt = performance.now();
  });
  const setBoolClient = (service: string) =>
    node.createClient<{ data: boolean }, { success: boolean; message: string }>(topic(`/${service}`), 'std_srvs/srv/SetBool');
  const clients = new Map<string, ReturnType<typeof setBoolClient>>();

  /** Calls a SetBool service and returns its message, or throws with the reason. */
  async function setBool(service: string, data: boolean, timeoutMs = 3000): Promise<string> {
    let client = clients.get(service);
    if (!client) clients.set(service, (client = setBoolClient(service)));
    if (!(await client.waitForService(2000))) throw new Error(`/${service} is not available`);
    const answer = await client.call({ data }, { timeoutMs });
    if (!answer.success) throw new Error(answer.message || `/${service} refused`);
    return answer.message;
  }

  async function trigger(service: string, timeoutMs = 3000): Promise<string> {
    const client = node.createClient<object, { success: boolean; message: string }>(topic(`/${service}`), 'std_srvs/srv/Trigger');
    if (!(await client.waitForService(2000))) throw new Error(`/${service} is not available`);
    const answer = await client.call({}, { timeoutMs });
    if (!answer.success) throw new Error(answer.message || `/${service} refused`);
    return answer.message;
  }

  // ros2_launch_manager runs in the robot's namespace, one for each robot.
  node.createSubscription<{ status: Parameters<typeof readManager>[0] }>(topic('/launch_manager/state'), 'diagnostic_msgs/msg/DiagnosticArray', (m) => {
    telemetry.stack = { ...readManager(m.status), at: performance.now() };
    onChange();
  });
  const managerClients = new Map<string, ReturnType<typeof node.createClient<unknown, { success: boolean; message: string }>>>();
  async function manage(service: string, type: string, request: unknown) {
    const client = managerClients.get(service) ?? node.createClient<unknown, { success: boolean; message: string }>(topic(`/launch_manager/${service}`), type);
    managerClients.set(service, client);
    const answer = await client.call(request, { timeoutMs: 5000 });
    if (!answer.success) throw new Error(answer.message);
  }
  const parameters = node.createClient<unknown, { results: { successful: boolean; reason: string }[] }>(topic('/launch_manager/set_parameters'), 'rcl_interfaces/srv/SetParameters');
  async function startStack(entry: string, options: Record<string, string>) {
    const list = Object.entries(options).map(([name, value]) => ({ name: `${entry}.${name}.value`, value: { type: 4, string_value: value } }));
    if (list.length) {
      const refused = (await parameters.call({ parameters: list }, { timeoutMs: 5000 })).results.find((r) => !r.successful);
      if (refused) throw new Error(refused.reason);
    }
    await manage(entry, 'std_srvs/srv/SetBool', { data: true });
  }
  // ~/stop ends only what the manager started; a launch from elsewhere is stopped by its entry.
  const stopStack = (external?: string) => external
    ? manage(external, 'std_srvs/srv/SetBool', { data: false })
    : manage('stop', 'std_srvs/srv/Trigger', {});

  const navigate = node.createActionClient<object, object>(topic('/navigate_to_pose'), 'nav2_msgs/action/NavigateToPose');
  let goal: GoalHandle<object> | undefined;

  async function send(client: typeof navigate, request: object, done: (status: number) => void) {
    if (!(await client.waitForServer(2000))) throw new Error('Nav2 is not available');
    const sent = await client.sendGoal(request);
    goal = sent;
    void sent.result.then(({ status }) => {
      if (goal === sent) goal = undefined;
      done(status);
    }).catch(() => undefined);
  }

  return {
    session,
    node,
    telemetry,
    setBool,
    startStack,
    stopStack,
    trigger,
    depthCamera,
    watchColor,
    watchOdometry,
    /** Calls back with the features now, and again each time the graph settles after a change. */
    async watchStack(apply: (has: Set<string>, odometry: boolean, robots: string[]) => void) {
      const read = () => {
        const found = robots();
        // The robot came up, or was renamed, after the page chose: start again with its names.
        if (real && found.length && pick(found, chosen()) !== namespace()) {
          keepView();
          return location.reload();
        }
        const graph = stack();
        apply(features(graph, namespace()), graph.published.has(topic('/odometry/filtered')), found);
      };
      read();
      // At most one read each 1.5 s: a stack that is loading changes all the time, and must still show its progress.
      let timer = 0;
      node.graph.onChange(() => {
        timer ||= window.setTimeout(() => {
          timer = 0;
          read();
        }, 1500);
      });
    },
    /** True while another node's /joy arrives. */
    get serviceJoy() {
      return performance.now() - serviceJoyAt < 1000;
    },
    sendJoy({ axes, buttons }: Joy) {
      const now = Date.now();
      joy.publish({ header: { stamp: { sec: Math.floor(now / 1000), nanosec: (now % 1000) * 1e6 }, frame_id: 'kiwi_console' }, axes, buttons });
    },
    drive({ vx, vy, wz }: Twist) {
      const now = Date.now();
      cmd.publish({
        header: { stamp: { sec: Math.floor(now / 1000), nanosec: (now % 1000) * 1e6 }, frame_id: frame('base_footprint') },
        twist: { linear: { x: vx, y: vy }, angular: { z: wz } },
      });
    },
    goTo({ x, y, yaw }: Pose2d, done: (status: number) => void) {
      const orientation = { z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) };
      return send(navigate, { pose: { header: { frame_id: frame('map') }, pose: { position: { x, y }, orientation } } }, done);
    },
    get hasGoal() {
      return goal !== undefined;
    },
    async cancel() {
      await goal?.cancel();
      if (!(await cancelAll.waitForService(1000))) return;
      await cancelAll.call({ goal_info: { goal_id: { uuid: new Uint8Array(16) }, stamp: { sec: 0, nanosec: 0 } } }, { timeoutMs: 3000 });
    },
  };
}

export type Robot = Awaited<ReturnType<typeof connect>>;
