// Turns a Cloudini CompressedPointCloud2 into the PointCloud2 that the viewer draws, in the browser.
import type { Cloudini } from './vendor/cloudini_wasm.js';

export const CLOUD_TYPE = 'point_cloud_interfaces/msg/CompressedPointCloud2';

/** point_cloud_interfaces (BSD-3-Clause), comments removed. */
export const CLOUD_DEFINITIONS = {
  [CLOUD_TYPE]: 'std_msgs/Header header\nuint32 height\nuint32 width\nsensor_msgs/PointField[] fields\nbool is_bigendian\nuint32 point_step\nuint32 row_step\nuint8[] compressed_data\nbool is_dense\nstring format',
};

export interface CompressedCloud {
  header: { stamp: { sec: number; nanosec: number }; frame_id: string };
  height: number;
  width: number;
  fields: unknown[];
  is_bigendian: boolean;
  point_step: number;
  row_step: number;
  compressed_data: Uint8Array;
  is_dense: boolean;
}

/** The viewer cannot resize its buffer, so every cloud has this many points. The Gemini 2 at decimation 2 gives up to 64000. */
export const CAPACITY = 1 << 17;

export function decodeCloud(wasm: Cloudini, { compressed_data: packed, ...cloud }: CompressedCloud) {
  const size = cloud.width * cloud.height * cloud.point_step;
  const input = wasm._malloc(packed.length);
  const output = wasm._malloc(size);
  try {
    wasm.HEAPU8.set(packed, input);
    const written = wasm._cldn_DecodeCompressedData(input, packed.length, output);
    if (written !== size && written !== cloud.width * cloud.height) throw new Error(`cloud decoded to ${written}, expected ${size} bytes`);
    const step = cloud.point_step;
    // All bits set reads as NaN: a point the viewer does not draw.
    const data = new Uint8Array(CAPACITY * step).fill(0xff);
    // ponytail: a cloud above the capacity keeps every nth point.
    const every = Math.ceil(size / step / CAPACITY) || 1;
    if (every === 1) data.set(wasm.HEAPU8.subarray(output, output + size));
    else for (let from = 0, to = 0; from < size; from += every * step, to += step) data.set(wasm.HEAPU8.subarray(output + from, output + from + step), to);
    return { ...cloud, height: 1, width: CAPACITY, row_step: CAPACITY * step, is_dense: false, data };
  } finally {
    wasm._free(input);
    wasm._free(output);
  }
}

export interface PlainCloud { width: number; height: number; point_step: number; row_step: number; data: Uint8Array }

/**
 * A cloud padded to the largest size it had, with points that are not drawn (NaN).
 * ponytail: the library (0.1.0) reuses a GPU buffer for data of another size, which three.js refuses, so a
 * growing octomap stops drawing. Remove once the library compares the sizes for equality.
 */
export function padCloud() {
  let most = 0;
  return (cloud: PlainCloud): PlainCloud => {
    const points = cloud.width * cloud.height;
    // Headroom, so a growing map does not get a new buffer with every message.
    if (points > most) most = Math.ceil(points * 1.5);
    const data = new Uint8Array(most * cloud.point_step).fill(0xff);
    data.set(cloud.data.subarray(0, points * cloud.point_step));
    return { ...cloud, width: most, height: 1, row_step: data.length, data };
  };
}
