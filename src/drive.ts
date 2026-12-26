// Pure teleop logic: operator input to a clamped twist, and when to send it.

/** The base's limits [m/s, rad/s]: the axis scales in Kiwi's lekiwi_control/config/base_teleop.yaml. */
export const LIMITS = { linear: 0.2, angular: 0.8 };

/** Operator intent, each in -1..1. Forward, left and counter-clockwise are positive. */
export interface Axes { x: number; y: number; turn: number }
export interface Twist { vx: number; vy: number; wz: number }

export const ZERO: Twist = { vx: 0, vy: 0, wz: 0 };

export function keyAxes(held: ReadonlySet<string>): Axes | null {
  const pair = (plus: string, minus: string) => Number(held.has(plus)) - Number(held.has(minus));
  if (!['forward', 'back', 'left', 'right', 'turnLeft', 'turnRight'].some((k) => held.has(k))) return null;
  return { x: pair('forward', 'back'), y: pair('left', 'right'), turn: pair('turnLeft', 'turnRight') };
}

/** Clamp to the limits. A diagonal is no faster than straight. A bad number stops that axis. */
export function toTwist(axes: Axes): Twist {
  const unit = (v: number) => (Number.isFinite(v) ? Math.max(-1, Math.min(1, v)) : 0);
  const x = unit(axes.x);
  const y = unit(axes.y);
  const norm = Math.max(1, Math.hypot(x, y));
  return {
    vx: (x / norm) * LIMITS.linear,
    vy: (y / norm) * LIMITS.linear,
    wz: unit(axes.turn) * LIMITS.angular,
  };
}

/**
 * What to publish on each tick: the command while the operator holds a control, then a few zeros,
 * then nothing, so an idle page never competes with another teleop source.
 */
export class CommandGate {
  private zeros = 0;
  next(command: Twist | null): Twist | null {
    if (command) {
      this.zeros = 3;
      return command;
    }
    if (this.zeros === 0) return null;
    this.zeros -= 1;
    return ZERO;
  }
}
