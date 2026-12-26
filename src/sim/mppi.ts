// Nav2's MPPI controller for an omni base, with the critics and values of Kiwi's nav2.yaml.
// ponytail: the critics are written from their definitions, not ported line by line.

export interface Pose { x: number; y: number; yaw: number }
export interface Twist { vx: number; vy: number; wz: number }
export type Point = [number, number];

const STEPS = 28;
const DT = 0.1;
const BATCH = 1250;
const STD = [0.2, 0.15, 0.4] as const;
const ACCEL = [1.0, 0.85, 3.4] as const;
const MAX = [0.2, 0.2, 0.8] as const;
const TEMPERATURE = 0.3;
const GAMMA = 0.015;
const PRUNE = 1.5;

const wrap = (a: number) => Math.atan2(Math.sin(a), Math.cos(a));
const clamp = (v: number, low: number, high: number) => Math.max(low, Math.min(high, v));
const gauss = () => Math.sqrt(-2 * Math.log(1 - Math.random())) * Math.cos(2 * Math.PI * Math.random());

export function createMppi() {
  const nominal = [0, 1, 2].map(() => new Float32Array(STEPS));
  const noise = [0, 1, 2].map(() => new Float32Array(BATCH * STEPS));
  const control = [0, 1, 2].map(() => new Float32Array(BATCH * STEPS));
  const xs = new Float32Array(BATCH * STEPS);
  const ys = new Float32Array(BATCH * STEPS);
  const yaws = new Float32Array(BATCH * STEPS);
  const score = new Float64Array(BATCH);

  return {
    reset: () => nominal.forEach((axis) => axis.fill(0)),
    /** The next velocity, or undefined when every trajectory collides. `cost` is the local costmap. */
    step(at: Pose, speed: Twist, full: Point[], goal: Pose, cost: (x: number, y: number) => number): Twist | undefined {
      // Prune: from the nearest path point to 1.5 m along it.
      const away = ([x, y]: Point) => Math.hypot(x - at.x, y - at.y);
      let first = 0;
      for (let i = 1; i < full.length; i++) if (away(full[i]!) < away(full[first]!)) first = i;
      let last = first;
      for (let length = 0; last < full.length - 1 && length < PRUNE; last++) length += Math.hypot(full[last + 1]![0] - full[last]![0], full[last + 1]![1] - full[last]![1]);
      const path = full.slice(first, last + 1);
      const end = path[path.length - 1]!;
      const distance = Math.hypot(end[0] - at.x, end[1] - at.y);

      const now = [speed.vx, speed.vy, speed.wz];
      let furthest = 0;
      for (let b = 0; b < BATCH; b++) {
        let { x, y, yaw } = at;
        const v = [...now];
        for (let t = 0; t < STEPS; t++) {
          const i = b * STEPS + t;
          for (let a = 0; a < 3; a++) {
            const wanted = clamp(nominal[a]![t]! + gauss() * STD[a]!, -MAX[a]!, MAX[a]!);
            v[a] = clamp(wanted, v[a]! - ACCEL[a]! * DT, v[a]! + ACCEL[a]! * DT);
            control[a]![i] = v[a]!;
            noise[a]![i] = v[a]! - nominal[a]![t]!;
          }
          x += (Math.cos(yaw) * v[0]! - Math.sin(yaw) * v[1]!) * DT;
          y += (Math.sin(yaw) * v[0]! + Math.cos(yaw) * v[1]!) * DT;
          yaw += v[2]! * DT;
          xs[i] = x;
          ys[i] = y;
          yaws[i] = yaw;
        }
        let nearest = 0;
        for (let p = 1; p < path.length; p++) if ((path[p]![0] - x) ** 2 + (path[p]![1] - y) ** 2 < (path[nearest]![0] - x) ** 2 + (path[nearest]![1] - y) ** 2) nearest = p;
        furthest = Math.max(furthest, nearest);
      }

      const follow = path[Math.min(path.length - 1, furthest + 4)]!;
      const align = path.slice(0, furthest + 16);
      const bearing = Math.atan2(follow[1] - at.y, follow[0] - at.x);
      const offPath = Math.abs(wrap(bearing - at.yaw)) > 0.785;
      let survivors = 0;
      for (let b = 0; b < BATCH; b++) {
        const base = b * STEPS;
        let total = 0;
        let costs = 0;
        let hit = false;
        for (let t = 0; t < STEPS; t += 2) {
          const c = cost(xs[base + t]!, ys[base + t]!);
          if (c >= 253 && c < 255) hit = true;
          else if (c < 255) costs += c;
        }
        if (hit) total += 1e6;
        else {
          survivors++;
          if (distance > 1) total += (3.5 / 254) * (costs / (STEPS / 2));
        }
        let toGoal = 0;
        let angle = 0;
        let heading = 0;
        let backwards = 0;
        for (let t = 0; t < STEPS; t++) {
          const i = base + t;
          toGoal += Math.hypot(xs[i]! - end[0], ys[i]! - end[1]);
          angle += Math.abs(wrap(yaws[i]! - goal.yaw));
          heading += Math.abs(wrap(Math.atan2(follow[1] - ys[i]!, follow[0] - xs[i]!) - yaws[i]!));
          backwards += Math.max(0, -control[0]![i]!) * DT;
        }
        if (distance < 1) total += (5 * toGoal) / STEPS;
        if (distance < 0.5) total += (3 * angle) / STEPS;
        else {
          let off = 0;
          for (let t = 3; t < STEPS; t += 4) {
            let best = Infinity;
            for (const [px, py] of align) best = Math.min(best, Math.hypot(xs[base + t]! - px, ys[base + t]! - py));
            off += best;
          }
          total += (15 * off) / (STEPS / 4) + 5 * backwards;
          if (offPath) total += (4 * heading) / STEPS;
        }
        if (distance > 1) total += 5 * Math.hypot(xs[base + STEPS - 1]! - follow[0], ys[base + STEPS - 1]! - follow[1]);
        for (let a = 0; a < 3; a++) for (let t = 0; t < STEPS; t++) total += (GAMMA / STD[a]! ** 2) * nominal[a]![t]! * noise[a]![base + t]!;
        score[b] = total;
      }
      if (!survivors) return undefined;

      const least = score.reduce((m, s) => Math.min(m, s), Infinity);
      const weight = score.map((s) => Math.exp(-(s - least) / TEMPERATURE));
      const sum = weight.reduce((m, w) => m + w, 0);
      for (let a = 0; a < 3; a++) {
        for (let t = 0; t < STEPS; t++) {
          let v = 0;
          for (let b = 0; b < BATCH; b++) v += weight[b]! * control[a]![b * STEPS + t]!;
          nominal[a]![t] = v / sum;
        }
      }
      const next = { vx: nominal[0]![0]!, vy: nominal[1]![0]!, wz: nominal[2]![0]! };
      // The next tick starts one step later.
      nominal.forEach((axis) => axis.copyWithin(0, 1));
      return next;
    },
  };
}
