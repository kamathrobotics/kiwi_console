// What the running robot offers, read from the ROS graph. No config of its own, and no DOM.

export interface GraphView {
  /** Topics with a publisher, and topics another node subscribes to. */
  published: ReadonlySet<string>;
  subscribed: ReadonlySet<string>;
  services: ReadonlySet<string>;
  actions: ReadonlySet<string>;
}

export const COLOR_TOPIC = '/gemini2/color/image_raw/compressed';
export const DEPTH_TOPIC = '/gemini2/depth/image_raw/compressedDepth';
/** Published with `pointcloud:=true`: coloured points, compressed with Cloudini. */
export const CLOUD_TOPIC = '/gemini2/depth_registered/points/compressed';

/** Each feature, and the thing in the graph that shows it is there. `data-needs` in index.html names them. */
const NEEDS: Record<string, [keyof GraphView, ...string[]]> = {
  estop: ['services', '/emergency_stop'],
  view: ['published', '/tf'],
  odometry: ['published', '/odometry/filtered'],
  map: ['published', '/map'],
  costmap: ['published', '/local_costmap/costmap'],
  lidar: ['published', '/scan'],
  tof: ['published', '/tof/pointcloud'],
  image: ['published', COLOR_TOPIC],
  depth: ['published', DEPTH_TOPIC],
  cloud: ['published', CLOUD_TOPIC],
  rgbd: ['published', DEPTH_TOPIC, COLOR_TOPIC],
  battery: ['published', '/battery_state'],
  monitor: ['published', '/collision_monitor_state'],
  // Only a localiser listens for a pose estimate.
  pose: ['subscribed', '/initialpose'],
  waypoints: ['services', '/record_waypoint'],
  send: ['services', '/nav2_send_goal'],
  savemap: ['services', '/save_map'],
  localize: ['services', '/localization'],
  clearmap: ['services', '/clear_map'],
  nav: ['actions', '/navigate_to_pose'],
  // Display-only 3D maps: `depth_costmap:=true pointcloud:=true`, and `ceiling_costmap:=true`.
  depthmap: ['published', '/depth_costmap/octomap_point_cloud_centers'],
  ceilingmap: ['published', '/ceiling_costmap/octomap_point_cloud_centers'],
};

export const features = (graph: GraphView, ns = ''): Set<string> => {
  const full = (name: string) => (ns && name !== '/tf' ? `/${ns}${name}` : name);
  const has = new Set(Object.entries(NEEDS).filter(([, [kind, ...names]]) => names.every((n) => graph[kind].has(full(n)))).map(([name]) => name));
  // AMCL: it takes a pose estimate, and has a fixed map that nothing switches or clears.
  if (has.has('pose') && !has.has('localize') && !has.has('clearmap')) has.add('amcl');
  return has;
};
