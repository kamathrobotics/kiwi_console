// The viewer's Worker: the library's displays plus `depth-cloud`.
import { Mesh, MeshBasicMaterial, TorusGeometry } from 'three';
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
  constructor(base = 'base_footprint') {
    super('footprint-ring');
    const material = new MeshBasicMaterial({ color: 0x8a93a6, transparent: true, opacity: 0.5 });
    this.setObject(new Mesh(new TorusGeometry(0.17, 0.004, 4, 64), material));
    this.frameOverride = base;
  }
}

/** Loaded on the first compressed cloud. */
let cloudini: ReturnType<typeof loadCloudini> | undefined;

/** Kiwi's own displays, for the viewer's Worker or, in the simulation, the page's viewer. */
export function registerDisplays(registry: DisplayRegistry) {
  attachTargetToBase();
  registry.registerDisplay('footprint-ring', (options) => new FootprintRing(options?.base as string | undefined));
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
