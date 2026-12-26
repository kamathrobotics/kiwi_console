import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { createRequire } from 'node:module';
import { fileURLToPath } from 'node:url';
import { test } from 'node:test';
import { CAPACITY, decodeCloud } from '../src/cloud.ts';
import load from '../src/vendor/cloudini_wasm.js';

// The vendor file is not an ES module: its Node branch expects these.
Object.assign(globalThis, { require: createRequire(import.meta.url), __filename: fileURLToPath(import.meta.url), __dirname: fileURLToPath(new URL('.', import.meta.url)) });

test('a cloud compressed by the robot decodes to its points and colours', async () => {
  // Made with lekiwi_bringup's compressor at 1 cm: four known points.
  const sample = JSON.parse(readFileSync(new URL('./fixtures/cloud.json', import.meta.url), 'utf8'));
  const wasm = await load({ locateFile: () => fileURLToPath(new URL('../src/vendor/cloudini_wasm.wasm', import.meta.url)) });
  const header = { stamp: { sec: 0, nanosec: 0 }, frame_id: 'camera' };
  const cloud = decodeCloud(wasm, { ...sample, header, fields: [], is_bigendian: false, is_dense: true, row_step: 64, compressed_data: Buffer.from(sample.data, 'base64') });
  assert.equal(cloud.width, CAPACITY);
  assert.equal(cloud.data.length, CAPACITY * 16);
  const view = new DataView(cloud.data.buffer);
  assert.ok(Number.isNaN(view.getFloat32(4 * 16, true)));
  const expected = [[0.1, 0.2, 1.0, 0xff0000], [0.5, -0.2, 2.0, 0x00ff00], [-0.3, 0.0, 0.5, 0x0000ff], [1.0, 1.0, 3.0, 0x808080]];
  // The filter may reorder the points: compare by colour.
  const points = new Map([0, 1, 2, 3].map((i) => [view.getUint32(16 * i + 12, true), [0, 4, 8].map((o) => view.getFloat32(16 * i + o, true))]));
  for (const [x, y, z, rgb] of expected) {
    points.get(rgb!)!.forEach((value, axis) => assert.ok(Math.abs(value - [x!, y!, z!][axis]!) < 0.011));
  }
});
