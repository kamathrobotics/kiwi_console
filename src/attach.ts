// The viewer poses a frame at the newest time its whole TF chain has data. In Teleop, `nav2_target` sits on the
// base but arrives at 15 Hz (the body at 30 Hz), so it and its marker trail a moving robot. While its parent is
// the base, keep that edge as static: it then follows the body exactly. In Navigate its parent is `map`, as sent.
import { TfBuffer } from 'zenoh-ros-web/viz';

type Insert = (this: TfBuffer, parent: string, child: string, ...rest: unknown[]) => boolean;

export function attachTargetToBase() {
  // ponytail: wraps a private method of the pinned library, which its listener calls directly. A library update
  // that renames it fails the test in logic.test.ts.
  const buffer = TfBuffer.prototype as unknown as { insert: Insert };
  const insert = buffer.insert;
  buffer.insert = function (parent, child, ...rest) {
    // rest: stamp, x, y, z, qx, qy, qz, qw, isStatic.
    if (child.endsWith('nav2_target') && parent.endsWith('base_footprint')) rest[8] = true;
    return insert.call(this, parent, child, ...rest);
  };
}
