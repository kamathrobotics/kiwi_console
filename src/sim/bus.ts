// A Zenoh router in one page: the simulated robot and the page each get a Transport, so the library
// does all the ROS encoding, discovery and services for the simulation as it does for Kiwi.
import type { IncomingQuery, LivelinessEvent, QueryReply, Sample, Transport } from 'zenoh-ros-web/zenoh';

/** True when two key expressions can name the same key: `*` is one chunk, `**` any number. */
export function intersects(a: string, b: string): boolean {
  const x = a.split('/');
  const y = b.split('/');
  const at = (i: number, j: number): boolean => {
    if (x[i] === '**') return at(i + 1, j) || (j < y.length && at(i, j + 1));
    if (y[j] === '**') return at(i, j + 1) || (i < x.length && at(i + 1, j));
    if (i === x.length || j === y.length) return i === x.length && j === y.length;
    return (x[i] === '*' || y[j] === '*' || x[i] === y[j]) && at(i + 1, j + 1);
  };
  return at(0, 0);
}

type Entry<H> = { key: string; handler: H };

export function createBus() {
  const subscribers = new Set<Entry<(sample: Sample) => void>>();
  const queryables = new Set<Entry<(query: IncomingQuery) => void>>();
  const watchers = new Set<Entry<(event: LivelinessEvent) => void>>();
  const tokens = new Map<object, string>();
  let ids = 0;

  function declare<T>(set: Set<T>, entry: T) {
    set.add(entry);
    return { id: ids++, undeclare: () => void set.delete(entry) };
  }
  const announce = (kind: LivelinessEvent['kind'], keyexpr: string) => {
    for (const w of watchers) if (intersects(w.key, keyexpr)) queueMicrotask(() => w.handler({ kind, keyexpr }));
  };

  /** A payload as the library expects it: its CDR body starts 8-byte aligned. */
  const aligned = (payload: Uint8Array) => {
    const copy = new Uint8Array(new ArrayBuffer(payload.length + 4), 4);
    copy.set(payload);
    return copy;
  };
  const put: Transport['put'] = (keyexpr, payload, opts) => {
    for (const s of subscribers) {
      if (!intersects(s.key, keyexpr)) continue;
      const sample: Sample = { keyexpr, kind: 'put', payload: aligned(payload), ...(opts?.attachment && { attachment: opts.attachment.slice() }) };
      queueMicrotask(() => subscribers.has(s) && s.handler(sample));
    }
    return true;
  };

  return function transport(): Transport & { readonly isOpen: boolean } {
    return {
      state: 'open',
      isOpen: true,
      zid: crypto.getRandomValues(new Uint8Array(16)),
      onState: () => () => undefined,
      put,
      declareSubscriber: (key, handler) => declare(subscribers, { key, handler }),
      declarePublisher: (keyexpr) => ({ id: ids++, keyexpr, put: (payload, opts) => put(keyexpr, payload, opts), undeclare: () => undefined }),
      declareQueryable: (key, handler) => declare(queryables, { key, handler }),
      get(keyexpr, opts) {
        const replies: QueryReply[] = [];
        const asked = [...queryables].filter((q) => intersects(q.key, keyexpr));
        if (!asked.length) return Promise.resolve(replies);
        return new Promise((resolve) => {
          let open = asked.length;
          const done = () => resolve(replies);
          const timer = setTimeout(done, opts?.timeoutMs ?? 10_000);
          for (const q of asked) {
            queueMicrotask(() => q.handler({
              keyexpr,
              parameters: opts?.parameters ?? '',
              ...(opts?.payload && { payload: aligned(opts.payload) }),
              ...(opts?.attachment && { attachment: opts.attachment.slice() }),
              reply: (payload, how) => replies.push({ keyexpr: how?.keyexpr ?? keyexpr, kind: 'put', payload: aligned(payload), ...(how?.attachment && { attachment: how.attachment.slice() }) }),
              finish: () => {
                if (--open) return;
                clearTimeout(timer);
                done();
              },
            }));
          }
        });
      },
      declareToken(keyexpr) {
        const token = {};
        tokens.set(token, keyexpr);
        announce('alive', keyexpr);
        return { id: ids++, undeclare: () => void (tokens.delete(token) && announce('dropped', keyexpr)) };
      },
      livelinessGet: (keyexpr) => Promise.resolve([...tokens.values()].filter((t) => intersects(keyexpr, t))),
      livelinessSubscribe(key, handler, history) {
        const declaration = declare(watchers, { key, handler });
        if (history) {
          const alive = [...tokens.values()].filter((t) => intersects(key, t));
          for (const keyexpr of alive) queueMicrotask(() => handler({ kind: 'alive', keyexpr }));
        }
        return declaration;
      },
      close: () => undefined,
    };
  };
}
