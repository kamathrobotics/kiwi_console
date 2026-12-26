// The 3D view over the reloads the page does itself (connect, disconnect, a new stack), so it does not jump
// back to the start. A refresh by hand stores nothing, and so opens the default view.

export interface Point { x: number; y: number; z: number }
/** Where the robot is in the fixed frame. */
export type Pose = Point & { heading: number };

/** A view as seen from the robot: the simulation and the real robot stand in different places. */
export interface KeptView {
  distance: number;
  pitch: number;
  scale: number;
  topDown: boolean;
  following: boolean;
  /** The camera's yaw less the robot's heading. */
  yaw: number;
  /** From the robot to the focal point, in the robot's own axes. */
  offset: Point;
}

type Seen = Pick<KeptView, 'distance' | 'pitch' | 'scale'> & { yaw: number; target: Point };

const turn = ({ x, y, z }: Point, by: number): Point => ({
  x: x * Math.cos(by) - y * Math.sin(by),
  y: x * Math.sin(by) + y * Math.cos(by),
  z,
});

export function fromRobot(view: Seen, robot: Pose, topDown: boolean, following: boolean): KeptView {
  const { distance, pitch, scale, target } = view;
  // While following, the focal point is the robot: a pan that has not glided back yet does not count.
  const offset = following ? { x: 0, y: 0, z: 0 }
    : turn({ x: target.x - robot.x, y: target.y - robot.y, z: target.z - robot.z }, -robot.heading);
  const yaw = Math.atan2(Math.sin(view.yaw - robot.heading), Math.cos(view.yaw - robot.heading));
  return { distance, pitch, scale, topDown, following, yaw, offset };
}

/** The yaw and focal point that show `robot` as `kept` showed it. */
export function toRobot(kept: KeptView, robot: Pose) {
  const off = turn(kept.offset, robot.heading);
  return { yaw: robot.heading + kept.yaw, target: { x: robot.x + off.x, y: robot.y + off.y, z: robot.z + off.z } };
}

let current: () => KeptView | undefined = () => undefined;

/** The 3D view says how to read itself. */
export const onKeepView = (read: typeof current) => (current = read);

/** The view this load took over, kept in case the page reloads again before the 3D view can show it. */
let pending: KeptView | undefined;

/** Call before a reload the page starts. */
export function keepView() {
  const view = current() ?? pending;
  if (view) sessionStorage.setItem('view', JSON.stringify(view));
}

/** Reads once: it leaves storage at once, so a refresh by hand never finds it. */
export function keptView(): KeptView | undefined {
  try {
    pending = JSON.parse(sessionStorage.getItem('view') ?? 'null') ?? undefined;
  } catch {
    pending = undefined;
  }
  sessionStorage.removeItem('view');
  return pending;
}
