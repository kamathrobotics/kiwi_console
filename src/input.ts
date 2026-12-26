// Keyboard. Reports which actions the operator holds now, and key presses. The gamepad goes to /joy instead.
import { keyAxes, type Axes } from './drive.ts';
import { actionFor, type Action, type Keys } from './keys.ts';

const HELD: ReadonlySet<Action> = new Set(['forward', 'back', 'left', 'right', 'turnLeft', 'turnRight', 'collision']);

/** `paused` is true while the settings are open: only the e-stop key works then. */
export function createInput(onPress: (action: Action) => void, keys: () => Keys, paused: () => boolean) {
  const down = new Set<string>();

  const typing = (target: EventTarget | null) => target instanceof HTMLInputElement && target.type === 'text';
  addEventListener('keydown', (event) => {
    if (typing(event.target) || event.ctrlKey || event.metaKey || event.altKey) return;
    const key = event.key.toLowerCase();
    const action = actionFor(keys(), key);
    if (!action || (paused() && action !== 'estop')) return;
    event.preventDefault();
    if (HELD.has(action)) down.add(key);
    else if (!event.repeat) onPress(action);
  });
  addEventListener('keyup', (event) => {
    // Space would otherwise also click the focused button.
    if (event.key === ' ' && !typing(event.target)) event.preventDefault();
    down.delete(event.key.toLowerCase());
  });

  // A page that loses focus gets no key releases, so drop everything held.
  addEventListener('blur', () => down.clear());
  document.addEventListener('visibilitychange', () => down.clear());

  const held = (): Set<Action> => new Set(document.hidden || paused() ? [] : [...down].flatMap((key) => actionFor(keys(), key) ?? []));
  /** Call on every tick. */
  const read = (): Axes | null => keyAxes(held());

  return { read, held };
}
