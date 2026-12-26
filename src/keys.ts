// What Kiwi's controls do, and which key and Steam Deck control does each. No DOM.

/** [id, what it does, default key (`KeyboardEvent.key`, lower case), Steam Deck control] */
export const ACTIONS = [
  ['forward', 'Drive forward', 'w', ''],
  ['back', 'Drive back', 's', ''],
  ['left', 'Strafe left', 'a', ''],
  ['right', 'Strafe right', 'd', ''],
  ['turnLeft', 'Turn left', 'q', ''],
  ['turnRight', 'Turn right', 'e', ''],
  ['estop', 'E-stop on / off', ' ', 'B'],
  ['mode', 'Teleop / Navigate', 'm', 'X'],
  ['record', 'Record waypoint', 'r', 'Y'],
  ['patrol', 'Follow waypoints on / off', 'p', 'A'],
  ['send', 'Send target (Navigate)', 'g', 'RJoy click'],
  ['saveMap', 'Save map', 'v', 'L5'],
  ['clear', 'Delete all waypoints', 'delete', '…'],
  ['collision', 'Hold: collision stop off', 'o', 'R1'],
  ['localize', 'Mapping / localization', 'l', 'R5'],
  ['stop', 'Cancel goal, go to Teleop', 'escape', ''],
  ['follow', 'Camera follows the robot', 'f', ''],
] as const;

export type Action = (typeof ACTIONS)[number][0];

/** Actions that share one box in the settings: [name, the stick that does it on the Deck, the actions in the order they are asked for]. */
export const GROUPS: readonly (readonly [string, string, readonly Action[]])[] = [
  ['Drive', 'LJoy', ['forward', 'left', 'back', 'right']],
  ['Rotate', 'RJoy', ['turnLeft', 'turnRight']],
];
export type Keys = Record<Action, string>;

export const defaultKeys = () => Object.fromEntries(ACTIONS.map(([id, , key]) => [id, key])) as Keys;

/** The saved keys over the defaults. Anything broken or doubled gives the defaults back. */
export function loadKeys(saved: string | null): Keys {
  const keys = defaultKeys();
  try {
    const stored = JSON.parse(saved ?? '{}') as Record<string, unknown>;
    for (const [id] of ACTIONS) if (typeof stored[id] === 'string' && stored[id]) keys[id] = stored[id];
  } catch {
    return defaultKeys();
  }
  return new Set(Object.values(keys)).size === ACTIONS.length ? keys : defaultKeys();
}

export const actionFor = (keys: Keys, key: string): Action | undefined => ACTIONS.find(([id]) => keys[id] === key)?.[0];

export const keyName = (key: string) =>
  key === ' ' ? 'Space' : key === 'escape' ? 'Esc' : key.startsWith('arrow') ? { arrowup: '↑', arrowdown: '↓', arrowleft: '←', arrowright: '→' }[key]! : key.length === 1 ? key.toUpperCase() : key[0]!.toUpperCase() + key.slice(1);
