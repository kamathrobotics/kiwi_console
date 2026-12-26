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

/** `?router=`, else the saved address, else the host that serves the page (`kiwi` when local or published). */
export function routerUrl(search: string, saved: string | null, host: string): string {
  const asked = new URLSearchParams(search).get('router') ?? saved;
  if (asked && /^wss?:\/\//.test(asked)) return asked;
  // A typed address: an IP or hostname, with or without a port.
  if (asked && /^[\w.-]+(:\d+)?$/.test(asked)) return `ws://${asked.includes(':') ? asked : `${asked}:7582`}`;
  // A published copy does not run on a robot.
  const away = ['', 'localhost', '127.0.0.1'].includes(host) || /\.(kamathrobotics\.com|workers\.dev)$/.test(host);
  return `ws://${away ? 'kiwi' : host}:7582`;
}

/** True when the drive mode or the e-stop makes a control useless, by its element id. */
export function blocked(id: string, { auto, estop, patrol }: { auto?: boolean; estop?: boolean; patrol?: boolean }): boolean {
  // Only Navigate has goals to send or cancel.
  if (id === 'send' || id === 'cancel') return !auto || (id === 'send' && !!estop);
  // These give Nav2 the wheels. A running patrol can always be stopped.
  return !!estop && (id === 'goal' || id === 'navigate' || (id === 'patrol' && !patrol));
}
