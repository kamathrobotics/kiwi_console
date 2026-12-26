// Runs the simulation in real time and reports what Kiwi's sensors would.
import loadMujoco from '@mujoco/mujoco';
import wasm from '@mujoco/mujoco/mujoco.wasm?url';
import { createPhysics, type Command } from './physics.ts';
import { createCamera } from './camera.ts';

export type ToWorker = { base: string } | { command: Command } | { active: boolean };
export type FromWorker =
  | { state: ReturnType<ReturnType<typeof createPhysics>['state']> }
  | { scan: Float32Array }
  | { tof: Float32Array }
  | { color: Uint8Array; depth: Uint8Array; k: number[] }
  | { error: string };

const post = (message: FromWorker) => self.postMessage(message);
const STOP: Command = { vx: 0, vy: 0, wz: 0 };
let command = STOP;
let commanded = 0;
let active = true;

async function file(url: URL) {
  const response = await fetch(url);
  if (!response.ok) throw new Error(`${url.pathname}: ${response.status}`);
  return response;
}

async function run(base: string) {
  const xml = await (await file(new URL('sim/arena.xml', base))).text();
  const meshes = Object.fromEntries(await Promise.all([...xml.matchAll(/file="([^"]+)"/g)].map(async ([, name]) =>
    [name!, new Uint8Array(await (await file(new URL(`share/lekiwi_description/meshes/${name}`, base))).arrayBuffer())] as const)));
  const physics = createPhysics(await loadMujoco({ locateFile: () => wasm }), xml, meshes);

  let camera: ReturnType<typeof createCamera> | undefined;
  try {
    camera = createCamera(physics);
  } catch (error) {
    // Without WebGL in a Worker there is no camera, and the page greys its controls.
    console.warn(error);
  }

  let last = performance.now();
  let tick = 0;
  let capturing = false;
  setInterval(() => {
    const now = performance.now();
    const seconds = Math.min((now - last) / 1000, 0.1);
    last = now;
    if (!active) return;
    // Like the robot's controller, stop when the commands stop coming.
    physics.step(seconds, now - commanded < 500 ? command : STOP);
    tick++;
    post({ state: physics.state() });
    if (tick % 6 === 0) post({ scan: physics.scan() });
    if (tick % 3 === 0) post({ tof: physics.tof() });
    if (camera && !capturing && tick % 6 === 3) {
      capturing = true;
      void camera.capture().then((images) => post({ ...images, k: camera.k() })).finally(() => (capturing = false));
    }
  }, 33);
}

self.onmessage = ({ data }: MessageEvent<ToWorker>) => {
  if ('base' in data) void run(data.base).catch((error: unknown) => post({ error: String(error) }));
  else if ('command' in data) {
    command = data.command;
    commanded = performance.now();
  } else active = data.active;
};
