import { ARCS } from './state.ts';
// The viewer's Worker: the library's displays plus `depth-cloud`.
import { BufferAttribute, Color, Group, Mesh, MeshBasicMaterial, RingGeometry } from 'three';
import { ObjectDisplay, pointCloudConverter, TfDisplay, type DisplayRegistry } from 'zenoh-ros-web/viz';
import { attachTargetToBase } from './attach.ts';
import { CLOUD_DEFINITIONS, CLOUD_TYPE, decodeCloud, padCloud, type CompressedCloud, type PlainCloud } from './cloud.ts';
import { depthToCloud, type Colors, type Intrinsics } from './depth.ts';
import loadCloudini from './vendor/cloudini_wasm.js';
import cloudiniWasm from './vendor/cloudini_wasm.wasm?url';

type Stamp = { sec: number; nanosec: number };
interface CompressedImage { header: { stamp: Stamp; frame_id: string }; format: string; data: Uint8Array }
const seconds = ({ sec, nanosec }: Stamp) => sec + nanosec / 1e9;

/** The last camera images, as the page passes them on. A display has no dispose hook, so each channel opens once. */
const cameras = new Map<string, CompressedImage[]>();
function camera(channel: string): CompressedImage[] {
  let frames = cameras.get(channel);
  if (frames) return frames;
  cameras.set(channel, (frames = []));
  new BroadcastChannel(channel).onmessage = ({ data }: MessageEvent<CompressedImage>) => {
    frames.push(data);
    if (frames.length > 8) frames.shift();
  };
  return frames;
}

/** The image taken closest to `stamp`, as pixels. */
async function colorsAt(frames: CompressedImage[], stamp: Stamp): Promise<Colors | undefined> {
  const gap = (f: CompressedImage) => Math.abs(seconds(f.header.stamp) - seconds(stamp));
  const nearest = [...frames].sort((a, b) => gap(a) - gap(b))[0];
  if (!nearest) return undefined;
  const bitmap = await createImageBitmap(new Blob([nearest.data as Uint8Array<ArrayBuffer>], { type: 'image/jpeg' }));
  const context = new OffscreenCanvas(bitmap.width, bitmap.height).getContext('2d', { willReadFrequently: true })!;
  context.drawImage(bitmap, 0, 0);
  bitmap.close();
  return context.getImageData(0, 0, context.canvas.width, context.canvas.height);
}

/** The TF display with the frames renamed. The axes sit in the scene; only the names are drawn over it. */
function namedFrames(options: Record<string, unknown>) {
  const display = new TfDisplay(options);
  // The library has no option for it, so reach into the display.
  const { labels } = display as unknown as { labels: { add(name: string, ...rest: unknown[]): void } };
  const rename = options.rename as Record<string, string>;
  const add = labels.add.bind(labels);
  let base = [Infinity, Infinity];
  let map = [Infinity, Infinity];
  labels.add = (full, ...rest) => {
    // Without the robot's namespace (robot1/base_link).
    const name = full.slice(full.lastIndexOf('/') + 1);
    const [x, y] = rest as number[];
    if (name === 'base_link') base = [x!, y!];
    let text = rename[name] ?? name;
    // odom starts on map, and only one of the two names fits there.
    if (name === 'map') map = [x!, y!];
    if (name === 'odom' && Math.hypot(x! - map[0]!, y! - map[1]!) < 0.15) text = '';
    // A frame on top of the base (all of them at the start) gets no name, or the names print over each other.
    if (name !== 'base_link' && Math.hypot(x! - base[0]!, y! - base[1]!) < 0.15) text = '';
    add(text, ...rest);
  };
  return display;
}

/**
 * Nav2's footprint as a ring fixed to the base, so it moves with the body. The published polygon holds points in
 * `odom` at 10 Hz, and jumps along behind a moving robot.
 * ponytail: the radius is a copy of `robot_radius` in nav2.yaml on the robot.
 */
class FootprintRing extends ObjectDisplay {
  constructor(base = 'base_footprint', color = 0x8a93a6, arcs = 0, stop = 0) {
    super('footprint-ring');
    // Flat bands on the floor: a thin calm ring, and over it the warnings, which blend into each other.
    const ring = new Group();
    const calm = new Mesh(new RingGeometry(0.166, 0.174, 96), new MeshBasicMaterial({ color, transparent: true, opacity: 0.7 }));
    calm.position.z = 0.035; // above the map and the costs
    ring.add(calm);
    if (arcs | stop) {
      const band = new RingGeometry(0.212, 0.248, 96);
      const at = band.getAttribute('position');
      const paint = new Float32Array(at.count * 4);
      const amber = new Color(0xffcd86), red = new Color(0xff4d6a), mixed = new Color();
      const level = (arc: number) => ((stop >> arc) & 1 ? red : (arcs >> arc) & 1 ? amber : undefined);
      for (let i = 0; i < at.count; i++) {
        // Between the middles of two arcs, the colour and its strength go from one to the other.
        const t = (Math.atan2(at.getY(i), at.getX(i)) / (2 * Math.PI) * ARCS - 0.5 + 2 * ARCS) % ARCS;
        const arc = Math.floor(t), f = t - arc;
        const from = level(arc), to = level((arc + 1) % ARCS);
        if (from || to) mixed.copy(from ?? to!).lerp(to ?? from!, f).toArray(paint, 4 * i);
        paint[4 * i + 3] = 0.95 * ((from ? 1 - f : 0) + (to ? f : 0));
      }
      band.setAttribute('color', new BufferAttribute(paint, 4));
      // On the floor, so the body hides the part behind it.
      const warning = new Mesh(band, new MeshBasicMaterial({ vertexColors: true, transparent: true }));
      warning.position.z = 0.035;
      warning.renderOrder = 10;
      ring.add(warning);
    }
    this.setObject(ring);
    this.frameOverride = base;
  }
}

/** Loaded on the first compressed cloud. */
let cloudini: ReturnType<typeof loadCloudini> | undefined;

/** Kiwi's own displays, for the viewer's Worker or, in the simulation, the page's viewer. */
export function registerDisplays(registry: DisplayRegistry) {
  attachTargetToBase();
  registry.registerDisplay('footprint-ring', (options) => new FootprintRing(options?.base as string | undefined, options?.color as number | undefined, options?.arcs as number | undefined, options?.stop as number | undefined));
  registry.registerDisplay('named-frames', namedFrames);
  // The point cloud display, fed by the robot's compressed cloud. The type must be known before it subscribes.
  const compressed: typeof pointCloudConverter = {
    ...pointCloudConverter,
    create(options, context) {
      context.node?.context.registerDefinitions(CLOUD_DEFINITIONS);
      return pointCloudConverter.create(options, context);
    },
  };
  registry.registerConverter('cloudini-cloud', compressed, () => ({
    messageType: CLOUD_TYPE,
    decode: async (message: CompressedCloud) => decodeCloud(await (cloudini ??= loadCloudini({ locateFile: () => cloudiniWasm })), message),
  }));
  registry.registerConverter('growing-cloud', pointCloudConverter, () => {
    const pad = padCloud();
    return { messageType: 'sensor_msgs/msg/PointCloud2', decode: async (message: PlainCloud) => pad(message) };
  });
  registry.registerConverter('depth-cloud', pointCloudConverter, (_topic, options) => {
    const frames = options.colorChannel ? camera(options.colorChannel as string) : [];
    const pad = padCloud(); // the number of valid depth pixels changes from image to image
    return {
      messageType: 'sensor_msgs/msg/CompressedImage',
      decode: async (message: CompressedImage) => pad(await depthToCloud(message, options.intrinsics as Intrinsics, await colorsAt(frames, message.header.stamp))),
    };
  });
}
