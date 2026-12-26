// The browser's gamepad as a `sensor_msgs/Joy`, and when the page may send it. No DOM, no ROS.

export interface Pad { axes: readonly number[]; buttons: readonly { pressed: boolean }[] }
export interface Joy { axes: number[]; buttons: number[] }

/**
 * Where each browser button (standard mapping) goes in `/joy`, by the names in Kiwi's
 * lekiwi_control/config/base_teleop.yaml and collision_toggle.yaml.
 * ponytail: D-pad, left stick click and the guide button are unmapped, as nothing on the robot reads them.
 * Index 11 ("settings", reset waypoints) is the Deck's … button, which SteamOS keeps from the browser. No other
 * button stands in for it, so that a stray press cannot delete waypoints.
 */
const BUTTONS: Record<number, number> = {
  0: 0, // A
  1: 1, // B
  2: 2, // X
  3: 3, // Y
  11: 8, // right stick click
  4: 9, // L1, the deadman
  5: 10, // R1
};

export function toJoy(pad: Pad): Joy {
  const buttons = new Array<number>(12).fill(0);
  for (const [from, to] of Object.entries(BUTTONS)) buttons[to] = pad.buttons[Number(from)]?.pressed ? 1 : 0;
  // ROS counts left and up as positive; the browser counts right and down.
  const axes = [0, 1, 2, 3].map((i) => 0 - (pad.axes[i] ?? 0));
  return { axes, buttons };
}

const RELEASED: Joy = { axes: [0, 0, 0, 0], buttons: new Array<number>(12).fill(0) };
const neutral = (joy: Joy) => joy.buttons.every((b) => !b) && joy.axes.every((a) => Math.abs(a) < 0.15);

/**
 * One sender at a time. The page stays quiet while another node's `/joy` arrives, and takes over only
 * once everything is released. When it stops, it sends one release, so no button stays held on the robot.
 */
export class JoyGate {
  private sending = false;

  next(serviceActive: boolean, pad: Pad | undefined): Joy | null {
    const joy = pad && !serviceActive ? toJoy(pad) : undefined;
    if (!joy) {
      const release = this.sending ? RELEASED : null;
      this.sending = false;
      return release;
    }
    this.sending ||= neutral(joy);
    return this.sending ? joy : null;
  }
}
