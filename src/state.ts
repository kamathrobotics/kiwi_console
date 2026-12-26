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

/** True when the drive mode or the e-stop makes a control useless, by its element id. */
export function blocked(id: string, { auto, estop, patrol }: { auto?: boolean; estop?: boolean; patrol?: boolean }): boolean {
  // Only Navigate has goals to send or cancel.
  if (id === 'send' || id === 'cancel') return !auto || (id === 'send' && !!estop);
  // These give Nav2 the wheels. A running patrol can always be stopped.
  return !!estop && (id === 'goal' || id === 'navigate' || (id === 'patrol' && !patrol));
}
