// The simulation's stand-in for Kiwi's navigation stack, with the values of its configuration:
// slam_toolbox's map (the pose is the true one), Nav2's costmaps, SmacPlanner2D, MPPI, the default
// behaviour tree with its recoveries, the velocity smoother and the collision monitor.
import { createMppi, type Point, type Pose, type Twist } from './mppi.ts';

export type { Point, Pose, Twist };

/** 4.2 m square around the start, 5 cm cells, row by row from the lower left. */
export const GRID = { resolution: 0.05, size: 84, origin: -2.1 };
const RADIUS = 0.17; // robot_radius
const LETHAL = 254;
const INSCRIBED = 253;
const UNKNOWN = 255;
const HALT: Twist = { vx: 0, vy: 0, wz: 0 };

const { resolution, size, origin } = GRID;
const column = (v: number) => Math.floor((v - origin) / resolution);
const inside = (i: number, j: number) => i >= 0 && i < size && j >= 0 && j < size;
const cellAt = (x: number, y: number) => (inside(column(x), column(y)) ? column(y) * size + column(x) : -1);
export const centre = (i: number) => origin + (i + 0.5) * resolution;
const wrap = (a: number) => Math.atan2(Math.sin(a), Math.cos(a));

/** A LaserScan in the base frame: the LD06 sits 45 mm behind the centre. */
export function scanPoints(ranges: ArrayLike<number>): Point[] {
  const points: Point[] = [];
  for (let i = 0; i < ranges.length; i++) {
    const range = ranges[i]!;
    const a = (i * 2 * Math.PI) / ranges.length;
    if (Number.isFinite(range)) points.push([range * Math.cos(a) - 0.045, range * Math.sin(a)]);
  }
  return points;
}

const toWorld = (at: Pose, [x, y]: Point): Point => [at.x + Math.cos(at.yaw) * x - Math.sin(at.yaw) * y, at.y + Math.sin(at.yaw) * x + Math.cos(at.yaw) * y];

/** Each beam: the cells it crosses are free, the one it ends in is hit. */
function trace(at: Pose, points: Point[], free: (cell: number) => void, hit: (cell: number) => void) {
  const [sx, sy] = toWorld(at, [-0.045, 0]);
  const hits: number[] = [];
  for (const point of points) {
    const [x, y] = toWorld(at, point);
    const length = Math.hypot(x - sx, y - sy);
    for (let d = 0; d < length - resolution; d += resolution) {
      const cell = cellAt(sx + ((x - sx) * d) / length, sy + ((y - sy) * d) / length);
      if (cell >= 0) free(cell);
    }
    const end = cellAt(x, y);
    if (end >= 0) hits.push(end);
  }
  hits.forEach(hit);
}

/** The mapper: evidence per cell, from the scans. Negative is free, positive occupied, 0 never seen. */
export function createMap() {
  const evidence = new Int8Array(size * size);
  return {
    add(at: Pose, points: Point[]) {
      trace(at, points, (c) => (evidence[c] = Math.max(-20, evidence[c]! - 1)), (c) => (evidence[c] = Math.min(20, evidence[c]! + 4)));
    },
    /** As an OccupancyGrid holds it: -1 unknown, 0 free, 100 occupied. */
    cells: () => Int8Array.from(evidence, (e) => (e === 0 ? -1 : e > 0 ? 100 : 0)),
    clear: () => void evidence.fill(0),
    load(cells: ArrayLike<number>) {
      evidence.set(Array.from(cells, (v) => (v < 0 ? 0 : v > 0 ? 20 : -20)));
    },
  };
}

/** Nav2's inflation layer: 253 within the robot's radius, then 252·e^(-3d), out to `radius`. */
export function inflate(lethal: ArrayLike<number>, radius: number, unknown?: (cell: number) => boolean): Uint8Array {
  const cost = new Uint8Array(size * size);
  const reach = Math.ceil(radius / resolution);
  if (unknown) for (let i = 0; i < cost.length; i++) if (unknown(i)) cost[i] = UNKNOWN;
  for (let i = 0; i < cost.length; i++) {
    if (!lethal[i]) continue;
    const [cx, cy] = [i % size, Math.floor(i / size)];
    cost[i] = LETHAL;
    for (let y = Math.max(0, cy - reach); y <= Math.min(size - 1, cy + reach); y++) {
      for (let x = Math.max(0, cx - reach); x <= Math.min(size - 1, cx + reach); x++) {
        const d = Math.hypot(x - cx, y - cy) * resolution;
        const value = d === 0 ? LETHAL : d <= RADIUS ? INSCRIBED : d <= radius ? Math.round(252 * Math.exp(-3 * (d - RADIUS))) : 0;
        const cell = y * size + x;
        if (value > (cost[cell] === UNKNOWN ? INSCRIBED - 1 : cost[cell]!)) cost[cell] = value;
      }
    }
  }
  return cost;
}

/** A costmap as Nav2 publishes it: -1 unknown, 100 lethal, 99 inscribed, 1..98 the rest. */
export const published = (cost: Uint8Array): Int8Array =>
  Int8Array.from(cost, (c) => (c === UNKNOWN ? -1 : c === LETHAL ? 100 : c === INSCRIBED ? 99 : c ? Math.max(1, Math.round((c * 98) / 252)) : 0));

/** SmacPlanner2D: A* on the global costmap, then smoothed. May end 0.25 m short of a blocked goal. */
export function plan(cost: Uint8Array, start: Point, goal: Point): Point[] | undefined {
  const from = cellAt(...start);
  if (from < 0) return undefined;
  const gap = (i: number) => Math.hypot(centre(i % size) - goal[0], centre(Math.floor(i / size)) - goal[1]) / resolution;
  const travelled = new Float32Array(size * size).fill(Infinity);
  const parent = new Int32Array(size * size).fill(-1);
  const open = new Map<number, number>([[from, gap(from)]]);
  travelled[from] = 0;
  let closest = from;
  while (open.size) {
    let at = -1;
    let best = Infinity;
    for (const [i, total] of open) if (total < best) [at, best] = [i, total];
    open.delete(at);
    if (gap(at) < gap(closest)) closest = at;
    if (gap(at) < 0.75) break;
    const [x, y] = [at % size, Math.floor(at / size)];
    for (let dy = -1; dy <= 1; dy++) {
      for (let dx = -1; dx <= 1; dx++) {
        if ((!dx && !dy) || !inside(x + dx, y + dy)) continue;
        const next = (y + dy) * size + x + dx;
        const c = cost[next]!;
        // A robot that already stands too close may still drive away.
        const near = Math.hypot(centre(x + dx) - start[0], centre(y + dy) - start[1]) < RADIUS;
        if (c >= INSCRIBED && c !== UNKNOWN && !(near && c === INSCRIBED)) continue;
        const through = travelled[at]! + Math.hypot(dx, dy) * (1 + (2 * (c === UNKNOWN ? 0 : c)) / 252);
        if (through >= travelled[next]!) continue;
        travelled[next] = through;
        parent[next] = at;
        open.set(next, through + gap(next));
      }
    }
  }
  if (gap(closest) * resolution > 0.25) return undefined;
  const raw: Point[] = [];
  for (let i = closest; i >= 0; i = parent[i]!) raw.unshift([centre(i % size), centre(Math.floor(i / size))]);
  raw[0] = start;
  if (gap(closest) < 1) raw[raw.length - 1] = goal;
  const path = raw.map((p): Point => [p[0], p[1]]);
  for (let round = 0; round < 100; round++) {
    for (let i = 1; i < path.length - 1; i++) {
      const p = path[i]!;
      const next: Point = [0, 1].map((a) => p[a]! + 0.2 * (raw[i]![a]! - p[a]!) + 0.3 * (path[i - 1]![a]! + path[i + 1]![a]! - 2 * p[a]!)) as Point;
      const cell = cellAt(...next);
      if (cell >= 0 && (cost[cell]! < INSCRIBED || cost[cell] === UNKNOWN)) path[i] = next;
    }
  }
  return path;
}

/**
 * Collision monitor's approach polygon, as Nav2's: the time to a collision is the time of the last step that is
 * still free, so it stops one step short and the robot can still drive away. Points already inside stop all.
 */
export function monitor(command: Twist, points: Point[]): { command: Twist; action: 0 | 3 } {
  const inside = (t: number) => {
    const at = { x: command.vx * t, y: command.vy * t, yaw: command.wz * t };
    const [cos, sin] = [Math.cos(at.yaw), Math.sin(at.yaw)];
    let count = 0;
    for (const [x, y] of points) {
      const [dx, dy] = [x - at.x, y - at.y];
      if (Math.abs(cos * dx + sin * dy) <= RADIUS && Math.abs(-sin * dx + cos * dy) <= RADIUS) count++;
    }
    return count >= 10;
  };
  const stopped = { command: { vx: 0, vy: 0, wz: 0 }, action: 3 as const };
  if (inside(0)) return stopped;
  for (let step = 0; step <= 8; step++) {
    if (!inside((step + 1) * 0.1)) continue;
    const scale = step / 8;
    return step ? { command: { vx: command.vx * scale, vy: command.vy * scale, wz: command.wz * scale }, action: 3 } : stopped;
  }
  return { command, action: 0 };
}

/** The velocity smoother's limits on acceleration. */
export function smooth(from: Twist, to: Twist, seconds: number): Twist {
  const axis = (a: number, b: number, limit: number) => a + Math.max(-limit * seconds, Math.min(limit * seconds, b - a));
  return { vx: axis(from.vx, to.vx, 1), vy: axis(from.vy, to.vy, 0.85), wz: axis(from.wz, to.wz, 3.4) };
}

/** `done` reports an action status, as Nav2's: 4 succeeded, 5 cancelled, 6 aborted. */
type Done = (status: number) => void;
type Recovery = { kind: 'spin'; left: number; last?: number } | { kind: 'wait'; until?: number } | { kind: 'backup'; from?: Point };

/** bt_navigator with navigate_to_pose_w_replanning_and_recovery. */
export function createNavigator(map: () => Int8Array) {
  const mppi = createMppi();
  /** The costmaps' obstacle layer: marked and cleared by each scan. */
  const seen = new Uint8Array(size * size);
  let goal: { pose: Pose; done: Done } | undefined;
  let path: Point[] = [];
  let planned = -Infinity;
  let reached = false;
  let progress: { x: number; y: number; time: number } | undefined;
  let retries = 0;
  let turn = 0;
  let cleared = false;
  let blocked: number | undefined;
  let recovery: Recovery | undefined;
  let speed = HALT;

  const costmap = (radius: number, fromMap: boolean) => {
    const cells = fromMap ? map() : undefined;
    return inflate(seen.map((s, i) => Number(s || cells?.[i] === 100)), radius, cells && ((i) => cells[i] === -1 && !seen[i]));
  };
  let local = costmap(0.2, false);
  const localCost = (x: number, y: number) => {
    const cell = cellAt(x, y);
    return cell < 0 ? UNKNOWN : local[cell]!;
  };

  function finish(status: number) {
    const done = goal?.done;
    goal = recovery = undefined;
    path = [];
    speed = HALT;
    mppi.reset();
    done?.(status);
  }

  /** Nothing to plan or follow: clear and try once more, then the recoveries in turn, six times in all. */
  function fail() {
    path = [];
    planned = -Infinity;
    progress = undefined;
    blocked = undefined;
    mppi.reset();
    seen.fill(0);
    if (!cleared) return void (cleared = true);
    cleared = false;
    if (retries++ >= 6) return finish(6);
    const next = turn++ % 4;
    if (next === 1) recovery = { kind: 'spin', left: 1.57 };
    else if (next === 2) recovery = { kind: 'wait' };
    else if (next === 3) recovery = { kind: 'backup' };
  }

  /** The behavior server: undefined once the recovery is over. */
  function recover(r: Recovery, at: Pose, now: number): Twist | undefined {
    if (r.kind === 'wait') return now < (r.until ??= now + 5) ? HALT : undefined;
    if (r.kind === 'spin') {
      if (r.last !== undefined) r.left -= Math.abs(wrap(at.yaw - r.last));
      r.last = at.yaw;
      return r.left > 0 ? { ...HALT, wz: 0.4 } : undefined;
    }
    r.from ??= [at.x, at.y];
    const behind = toWorld(at, [-0.15 * 1.5, 0]);
    const c = localCost(...behind);
    return Math.hypot(at.x - r.from[0], at.y - r.from[1]) < 0.3 && !(c >= INSCRIBED && c < UNKNOWN) ? { ...HALT, vx: -0.15 } : undefined;
  }

  function control(at: Pose, now: number): Twist {
    if (!goal) return HALT;
    if (recovery) {
      const command = recover(recovery, at, now);
      if (command) return command;
      recovery = undefined;
    }
    const { pose } = goal;
    // The goal checker is stateful: once in place, only the heading counts.
    reached ||= Math.hypot(pose.x - at.x, pose.y - at.y) < 0.1;
    if (reached && Math.abs(wrap(pose.yaw - at.yaw)) < 0.15) {
      finish(4);
      return HALT;
    }
    if (now - planned >= 1) {
      // Replan once a second, as the tree does, unless the path is still clear near the goal.
      const stale = !path.length || path.some(([x, y]) => [INSCRIBED, LETHAL].includes(localCost(x, y)));
      if (stale || Math.hypot(pose.x - at.x, pose.y - at.y) > 4) {
        const next = plan(costmap(0.25, true), [at.x, at.y], [pose.x, pose.y]);
        if (!next) {
          fail();
          return HALT;
        }
        path = next;
      }
      planned = now;
    }
    // SimpleProgressChecker: 25 cm in 8 s.
    if (!progress || Math.hypot(at.x - progress.x, at.y - progress.y) > 0.25 || reached) progress = { x: at.x, y: at.y, time: now };
    else if (now - progress.time > 8) {
      fail();
      return HALT;
    }
    if (reached) return { ...HALT, wz: Math.max(-0.8, Math.min(0.8, 2 * wrap(pose.yaw - at.yaw))) };
    const command = mppi.step(at, speed, path, pose, localCost);
    if (command) {
      blocked = undefined;
      return command;
    }
    // failure_tolerance
    if (now - (blocked ??= now) > 0.3) fail();
    return HALT;
  }

  function start() {
    path = [];
    planned = -Infinity;
    reached = false;
    progress = undefined;
    retries = turn = 0;
    cleared = false;
    blocked = recovery = undefined;
    mppi.reset();
  }

  return {
    get active() {
      return !!goal;
    },
    get recovering() {
      return recovery?.kind;
    },
    get path() {
      return path;
    },
    costmaps: () => ({ local, global: costmap(0.25, true) }),
    observe(at: Pose, points: Point[]) {
      trace(at, points, (c) => (seen[c] = 0), (c) => (seen[c] = 1));
      local = costmap(0.2, false);
    },
    clear: () => void seen.fill(0),
    goTo(pose: Pose, done: Done) {
      finish(5);
      start();
      goal = { pose, done };
    },
    cancel() {
      finish(5);
    },
    /** The velocity to drive now, from the robot's pose at time `now` in seconds. */
    step(at: Pose, now: number): Twist {
      const command = control(at, now);
      speed = goal ? smooth(speed, command, 0.1) : HALT;
      return speed;
    },
  };
}
