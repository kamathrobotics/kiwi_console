// Pure state helpers: toggle state from ROS service events, and the router address.

export interface SetBoolEvent {
  info: { event_type: number; client_gid: ArrayLike<number>; sequence_number: bigint | number };
  request: { data: boolean }[];
  response: { success: boolean }[];
}

const REQUEST_RECEIVED = 1; // service_msgs/msg/ServiceEventInfo
const RESPONSE_SENT = 2;

/**
 * Follows `<service>/service_event`. A state changes only when the server answers a request with
 * success, so the returned function gives the new state then, and undefined otherwise.
 */
export function toggleTracker(): (event: SetBoolEvent) => boolean | undefined {
  const pending = new Map<string, boolean>();
  return ({ info, request, response }) => {
    const key = `${Array.from(info.client_gid)}:${info.sequence_number}`;
    if (info.event_type === REQUEST_RECEIVED && request[0]) {
      pending.set(key, request[0].data);
      if (pending.size > 16) pending.delete(pending.keys().next().value!);
    } else if (info.event_type === RESPONSE_SENT) {
      const wanted = pending.get(key);
      pending.delete(key);
      if (response[0]?.success) return wanted;
    }
    return undefined;
  };
}

/** A ws:// or wss:// URL, or an IP or hostname with or without a port. */
export const validAddress = (typed: string) => /^wss?:\/\/\S+$/.test(typed) || /^[\w.-]+(:\d+)?$/.test(typed);

/** `?router=`, else the saved address, else the host that serves the page (`kiwi` when local or published). */
export function routerUrl(search: string, saved: string | null, host: string): string {
  const asked = new URLSearchParams(search).get('router') ?? saved;
  if (asked && validAddress(asked)) return asked.includes('://') ? asked : `ws://${asked.includes(':') ? asked : `${asked}:7582`}`;
  // A published copy does not run on a robot.
  const away = ['', 'localhost', '127.0.0.1'].includes(host) || /\.(kamathrobotics\.com|workers\.dev)$/.test(host);
  return `ws://${away ? 'kiwi' : host}:7582`;
}

/** What to tell the user when the robot at `url` did not connect. `secure`: the page came over https. */
export function connectFailure(url: string, secure: boolean, reason: string): string {
  const { protocol, hostname } = new URL(url);
  // An https page may open ws:// only to an IP address, localhost or a .local name.
  if (secure && protocol === 'ws:' && !/^([\d.]+|\[.*\]|localhost|.+\.local)$/.test(hostname)) {
    return `"${hostname}" is blocked here. Use the robot's IP.`;
  }
  return `Can't reach ${hostname}: ${reason}.${secure ? ' Check local network access.' : ''}`;
}

/** One launch of ros2_launch_manager: its state, the choices of its options and the chosen ones. */
export interface Entry { name: string; state: 'stopped' | 'starting' | 'running' | 'stopping' | 'external'; problem: string; stoppable: boolean; choices: Record<string, string[]>; running: Record<string, string> }
export interface Guard { name: string; level: 'ok' | 'warn' | 'block' | 'unknown'; value: number | null; onUnknown: string; data: Record<string, string> }
export interface Manager { entries: Entry[]; guards: Guard[] }
interface Status { name: string; message: string; hardware_id: string; values: { key: string; value: string }[] }

/** Reads the manager's diagnostic_msgs/DiagnosticArray on /launch_manager/state. */
export function readManager(statuses: Status[]): Manager {
  const manager: Manager = { entries: [], guards: [] };
  for (const status of statuses) {
    const get = (key: string) => status.values.find((v) => v.key === key)?.value ?? '';
    if (status.hardware_id === 'guard') {
      const value = get('value') === '' ? null : Number(get('value'));
      const data = Object.fromEntries(status.values.filter((v) => v.key.startsWith('data:')).map((v) => [v.key.slice(5), v.value]));
      manager.guards.push({ name: status.name, level: status.message as Guard['level'], value, onUnknown: get('on_unknown'), data });
      continue;
    }
    const entry: Entry = { name: status.name, state: get('state') as Entry['state'], problem: '', stoppable: false, choices: {}, running: {} };
    if (status.message !== entry.state) entry.problem = status.message;
    // Started outside the manager, and its config allows stopping it.
    entry.stoppable = get('stoppable') === 'true';
    for (const { key, value } of status.values) {
      const [kind, option] = key.split(':');
      if (!option) continue;
      if (kind === 'value') entry.choices[option] ??= [];
      else if (kind === 'choice') (entry.choices[option] ??= []).push(value);
      else if (kind === 'running') entry.running[option] = value;
    }
    manager.entries.push(entry);
  }
  return manager;
}

/** The launch that runs, if any; else one that something else started. */
export function activeEntry(manager: Manager): Entry | undefined {
  return manager.entries.find((e) => e.state !== 'stopped' && e.state !== 'external') ?? manager.entries.find((e) => e.state === 'external');
}

/** What the guards say: 2 forbids a start, 1 is a warning. The text is empty when all is well. */
export function guardReport(guards: Guard[]): { level: 0 | 1 | 2; text: string } {
  let level: 0 | 1 | 2 = 0;
  const texts: string[] = [];
  for (const guard of guards) {
    if (guard.level === 'ok' || (guard.level === 'unknown' && guard.onUnknown === 'ignore')) continue;
    const blocks = guard.level === 'block' || (guard.level === 'unknown' && guard.onUnknown === 'block');
    level = blocks ? 2 : level || 1;
    const name = guard.name[0].toUpperCase() + guard.name.slice(1).replace(/_/g, ' ');
    const word = guard.level === 'unknown' ? 'unknown' : blocks ? 'critical' : guard.name === 'battery' ? 'low' : 'warning';
    const percent = guard.name === 'battery' && guard.value !== null && guard.level !== 'unknown' ? `: ${Math.round(guard.value * 100)}%` : '';
    texts.push(`${name} ${word}${percent}.`);
  }
  return { level, text: texts.join(' ') };
}

/** True when the drive mode or the e-stop makes a control useless, by its element id. */
export function blocked(id: string, { auto, estop, patrol }: { auto?: boolean; estop?: boolean; patrol?: boolean }): boolean {
  // Only Navigate has goals to send or cancel.
  if (id === 'send' || id === 'cancel') return !auto || (id === 'send' && !!estop);
  // These give Nav2 the wheels. A running patrol can always be stopped.
  return !!estop && (id === 'goal' || id === 'navigate' || (id === 'patrol' && !patrol));
}

/** The first value that is a real number: a monitor that cannot read sends nothing, or NaN. */
export const reading = (...values: (number | null | undefined)[]): number | undefined => values.find((v): v is number => Number.isFinite(v));

/** The map state in words. The robot says "localizing" both at first and after "lost": the second is a new try. */
export function mapLabel(state: 'mapping' | 'switching' | 'localized' | 'localizing' | 'lost', wasLost: boolean): string {
  if (state === 'localizing' && wasLost) return 'Relocalizing';
  return { mapping: 'Mapping', switching: 'Switching', localized: 'Localized', localizing: 'Localizing', lost: 'Lost' }[state];
}

/** A slow average for a reading that jumps, taken 5 times a second: about 10 s to follow. A large step shows at once. */
export const steady = (shown: number | undefined, next: number | undefined): number | undefined =>
  shown === undefined || next === undefined || Math.abs(next - shown) > 1 ? next : shown + (next - shown) * 0.02;

export interface Scan { header: { frame_id: string }; angle_min?: number; angle_increment: number; range_min: number; ranges: ArrayLike<number> }
export const ARCS = 24;

/**
 * Which arcs of the footprint ring face something near, as bits. Arc 0 starts straight ahead and they run
 * counter-clockwise. `pose` is the laser's in the base frame. The collision monitor says that it acts, not
 * where, so the direction comes from the LiDAR, its only source.
 */
export function nearArcs({ angle_min = 0, angle_increment, range_min, ranges }: Scan, { translation: at, rotation: q }: { translation: { x: number; y: number }; rotation: { x: number; y: number; z: number; w: number } }, reach = 0.4): number {
  const hits = new Array<number>(ARCS).fill(0);
  for (let i = 0; i < ranges.length; i++) {
    const range = ranges[i]!;
    if (!(range >= range_min)) continue;
    const a = angle_min + i * angle_increment;
    const px = range * Math.cos(a), py = range * Math.sin(a);
    const x = at.x + (1 - 2 * (q.y * q.y + q.z * q.z)) * px + 2 * (q.x * q.y - q.w * q.z) * py;
    const y = at.y + 2 * (q.x * q.y + q.w * q.z) * px + (1 - 2 * (q.x * q.x + q.z * q.z)) * py;
    if (Math.hypot(x, y) <= reach) hits[Math.floor(((Math.atan2(y, x) / (2 * Math.PI) + 1) % 1) * ARCS) % ARCS]!++;
  }
  // One point alone is noise.
  return hits.reduce((bits, n, arc) => (n > 1 ? bits | (1 << arc) : bits), 0);
}
