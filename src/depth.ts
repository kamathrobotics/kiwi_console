// Turns a `compressedDepth` image (16UC1, millimetres, PNG) into a point cloud in the camera's
// optical frame, in the browser, so the robot sends only the small compressed image.

/** Pinhole intrinsics from CameraInfo: `k[0]`, `k[4]`, `k[2]`, `k[5]`. */
export interface Intrinsics { fx: number; fy: number; cx: number; cy: number }

export interface DepthImage { width: number; height: number; data: Uint16Array }

/** compressed_depth_image_transport puts this many bytes of configuration before the PNG. */
const CONFIG_BYTES = 12;

/** Decodes a 16-bit greyscale, non-interlaced PNG, which is what the transport writes. */
export async function decodePng16(png: Uint8Array): Promise<DepthImage> {
  const view = new DataView(png.buffer, png.byteOffset, png.byteLength);
  if (png.length < 33 || view.getUint32(0) !== 0x89504e47) throw new Error('depth image is not a PNG');
  const width = view.getUint32(16);
  const height = view.getUint32(20);
  if (png[24] !== 16 || png[25] !== 0 || png[28] !== 0) throw new Error('depth PNG must be 16-bit greyscale');
  const chunks: Uint8Array<ArrayBuffer>[] = [];
  for (let at = 8; at + 8 <= png.length; ) {
    const length = view.getUint32(at);
    if (view.getUint32(at + 4) === 0x49444154) chunks.push(new Uint8Array(png.subarray(at + 8, at + 8 + length)));
    at += 12 + length;
  }
  const inflated = new Blob(chunks).stream().pipeThrough(new DecompressionStream('deflate'));
  const raw = new Uint8Array(await new Response(inflated).arrayBuffer());
  const stride = width * 2;
  if (raw.length !== (stride + 1) * height) throw new Error('depth PNG has the wrong size');
  const bytes = new Uint8Array(stride * height);
  for (let y = 0; y < height; y++) {
    const filter = raw[y * (stride + 1)]!;
    for (let x = 0; x < stride; x++) {
      const at = y * stride + x;
      const a = x >= 2 ? bytes[at - 2]! : 0; // left
      const b = y > 0 ? bytes[at - stride]! : 0; // up
      const c = x >= 2 && y > 0 ? bytes[at - stride - 2]! : 0; // up-left
      let predicted = 0;
      if (filter === 1) predicted = a;
      else if (filter === 2) predicted = b;
      else if (filter === 3) predicted = (a + b) >> 1;
      else if (filter === 4) {
        const pa = Math.abs(b - c);
        const pb = Math.abs(a - c);
        const pc = Math.abs(a + b - 2 * c);
        predicted = pa <= pb && pa <= pc ? a : pb <= pc ? b : c;
      }
      bytes[at] = raw[y * (stride + 1) + 1 + x]! + predicted;
    }
  }
  const data = new Uint16Array(width * height);
  for (let i = 0; i < data.length; i++) data[i] = (bytes[2 * i]! << 8) | bytes[2 * i + 1]!; // PNG is big-endian
  return { width, height, data };
}

/**
 * Every `step`-th pixel as x right, y down, z forward in metres. A pixel without depth is NaN: the
 * viewer cannot resize its buffer, so every frame has the same number of points.
 */
export function project({ width, height, data }: DepthImage, { fx, fy, cx, cy }: Intrinsics, step: number): Float32Array {
  const points = new Float32Array(Math.ceil(width / step) * Math.ceil(height / step) * 3);
  let n = 0;
  for (let v = 0; v < height; v += step) {
    for (let u = 0; u < width; u += step) {
      const z = data[v * width + u]! / 1000 || NaN;
      points[n++] = ((u - cx) * z) / fx;
      points[n++] = ((v - cy) * z) / fy;
      points[n++] = z;
    }
  }
  return points;
}

interface Compressed { header: { stamp: { sec: number; nanosec: number }; frame_id: string }; format: string; data: Uint8Array }

/** The camera image that depth is registered to: RGBA pixels of the same view. */
export interface Colors { width: number; height: number; data: Uint8ClampedArray }

/**
 * x, y, z, rgb per point. The pixel of each point is the pixel `project` sampled, so colour and depth
 * line up; without an image the points are grey.
 */
export function paint(points: Float32Array, depth: { width: number; height: number }, step: number, colors?: Colors): Uint8Array {
  const count = points.length / 3;
  const out = new ArrayBuffer(count * 16);
  const xyz = new Float32Array(out);
  const rgb = new Uint32Array(out);
  const columns = Math.ceil(depth.width / step);
  for (let i = 0; i < count; i++) {
    xyz.set(points.subarray(3 * i, 3 * i + 3), 4 * i);
    let color = 0x808080;
    if (colors) {
      const u = Math.floor(((i % columns) * step * colors.width) / depth.width);
      const v = Math.floor((Math.floor(i / columns) * step * colors.height) / depth.height);
      const at = 4 * (v * colors.width + u);
      color = (colors.data[at]! << 16) | (colors.data[at + 1]! << 8) | colors.data[at + 2]!;
    }
    rgb[4 * i + 3] = color;
  }
  return new Uint8Array(out);
}

/** A compressedDepth message as the PointCloud2 that the viewer's point cloud display draws. */
export async function depthToCloud(message: Compressed, intrinsics: Intrinsics, colors?: Colors, step = 4) {
  if (!/^16UC1; compressedDepth( png)?$/i.test(message.format)) {
    throw new Error(`unsupported depth format "${message.format}"`);
  }
  const image = await decodePng16(message.data.subarray(CONFIG_BYTES));
  const points = project(image, intrinsics, step);
  const count = points.length / 3;
  return {
    header: message.header,
    height: 1,
    width: count,
    fields: ['x', 'y', 'z', 'rgb'].map((name, i) => ({ name, offset: 4 * i, datatype: 7, count: 1 })),
    is_bigendian: false,
    point_step: 16,
    row_step: 16 * count,
    data: paint(points, image, step, colors),
    is_dense: false,
  };
}
