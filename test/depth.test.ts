import { test } from 'node:test';
import assert from 'node:assert/strict';
import { deflateSync } from 'node:zlib';
import { decodePng16, paint, project } from '../src/depth.ts';

/** A 3x2 16-bit greyscale PNG using the Sub and Up filters. CRCs are zero: the decoder skips them. */
function png(rows: number[][]): Uint8Array {
  const chunk = (type: string, body: Uint8Array) => {
    const out = Buffer.alloc(12 + body.length);
    out.writeUInt32BE(body.length, 0);
    out.write(type, 4);
    out.set(body, 8);
    return out;
  };
  const header = Buffer.alloc(13);
  header.writeUInt32BE(rows[0]!.length, 0);
  header.writeUInt32BE(rows.length, 4);
  header[8] = 16;
  const bytes = rows.map((row) => row.flatMap((v) => [v >> 8, v & 255]));
  const filtered = bytes.flatMap((row, y) => {
    const filter = y === 0 ? 1 : 2;
    return [filter, ...row.map((v, x) => (v - (filter === 1 ? (row[x - 2] ?? 0) : bytes[y - 1]![x]!)) & 255)];
  });
  return Buffer.concat([
    Buffer.from([137, 80, 78, 71, 13, 10, 26, 10]),
    chunk('IHDR', header),
    chunk('IDAT', deflateSync(Buffer.from(filtered))),
    chunk('IEND', new Uint8Array()),
  ]);
}

test('depth PNG decodes to millimetres and projects through the pinhole model', async () => {
  const image = await decodePng16(png([[1000, 0, 65535], [2000, 500, 1]]));
  assert.deepEqual(Array.from(image.data), [1000, 0, 65535, 2000, 500, 1]);
  const points = project(image, { fx: 2, fy: 2, cx: 1, cy: 0 }, 2);
  // Pixels (0,0) and (2,0); row 1 is skipped by the step of 2.
  assert.deepEqual(Array.from(points.slice(0, 3)), [-0.5, 0, 1]);
  assert.equal(points.length, 6);
  // A pixel without depth stays in the cloud as NaN, so the size does not change between frames.
  const holes = project(image, { fx: 2, fy: 2, cx: 1, cy: 0 }, 1);
  assert.equal(holes.length, 18);
  assert.ok(Number.isNaN(holes[5]));
  // Each point takes the colour of its own pixel: here pixel (2, 1) of a 3x2 image is red.
  const pixels = new Uint8ClampedArray(3 * 2 * 4);
  pixels.set([255, 0, 0, 255], 4 * 5);
  const painted = new Uint32Array(paint(holes, image, 1, { width: 3, height: 2, data: pixels }).buffer);
  assert.equal(painted[4 * 5 + 3], 0xff0000);
  assert.equal(painted[3], 0);
  await assert.rejects(decodePng16(new Uint8Array(40)));
});
