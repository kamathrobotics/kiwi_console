/** Depth in millimetres as a `compressedDepth` payload: 12 bytes of configuration, then a 16-bit PNG. */
export async function compressedDepth(width: number, height: number, depth: Uint16Array): Promise<Uint8Array> {
  const stride = 2 * width + 1; // each row starts with its filter byte, here 0
  const raw = new Uint8Array(stride * height);
  const rows = new DataView(raw.buffer);
  for (let y = 0; y < height; y++) for (let x = 0; x < width; x++) rows.setUint16(y * stride + 1 + 2 * x, depth[y * width + x]!);
  const packed = new Blob([raw]).stream().pipeThrough(new CompressionStream('deflate'));
  const idat = new Uint8Array(await new Response(packed).arrayBuffer());
  const out = new Uint8Array(12 + 8 + 25 + 12 + idat.length + 12);
  const view = new DataView(out.buffer);
  out.set([0x89, 0x50, 0x4e, 0x47, 13, 10, 26, 10], 12);
  let at = 20;
  // ponytail: chunk checksums stay zero. The page's own decoder reads this and checks none.
  const chunk = (type: string, body: Uint8Array) => {
    view.setUint32(at, body.length);
    out.set([...type].map((c) => c.charCodeAt(0)), at + 4);
    out.set(body, at + 8);
    at += 12 + body.length;
  };
  const header = new Uint8Array(13);
  new DataView(header.buffer).setUint32(0, width);
  new DataView(header.buffer).setUint32(4, height);
  header[8] = 16;
  chunk('IHDR', header);
  chunk('IDAT', idat);
  chunk('IEND', new Uint8Array(0));
  return out;
}
