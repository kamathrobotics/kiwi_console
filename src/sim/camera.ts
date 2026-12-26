// The simulated Gemini 2: the scene's geoms drawn from the model's camera, as colour and as depth.
import * as T from 'three';
import { compressedDepth } from './png.ts';
import type { createPhysics } from './physics.ts';

export const WIDTH = 640;
export const HEIGHT = 360;

export function createCamera({ model, data, base, camera }: ReturnType<typeof createPhysics>) {
  const canvas = new OffscreenCanvas(WIDTH, HEIGHT);
  const renderer = new T.WebGLRenderer({ canvas, antialias: true });
  renderer.setSize(WIDTH, HEIGHT, false);
  const scene = new T.Scene();
  const sky = new T.Color(0x4d80b3);
  const sun = new T.DirectionalLight(0xffffff, 1.6);
  sun.position.set(-2, -3, 5);
  scene.add(sun, new T.AmbientLight(0xffffff, 1.2));
  const lens = new T.PerspectiveCamera(model.cam_fovy[camera]!, WIDTH / HEIGHT, 0.02, 12);
  lens.matrixAutoUpdate = false;

  const robot = model.body_rootid[base]!;
  const shapes: [number, T.Object3D][] = [];
  for (let i = 0; i < model.ngeom; i++) {
    if (model.body_rootid[model.geom_bodyid[i]!] === robot) continue;
    const [a, b, c] = [0, 1, 2].map((k) => model.geom_size[3 * i + k]!) as [number, number, number];
    const type = model.geom_type[i]!;
    const shape = type === 0 ? new T.PlaneGeometry(10, 10)
      : type === 2 ? new T.SphereGeometry(a, 24, 16)
      : type === 5 ? new T.CylinderGeometry(a, a, 2 * b, 24).rotateX(Math.PI / 2)
      : type === 6 ? new T.BoxGeometry(2 * a, 2 * b, 2 * c)
      : undefined;
    if (!shape) continue;
    const material = model.geom_matid[i]!;
    const rgba = material < 0 ? model.geom_rgba : model.mat_rgba;
    const at = 4 * (material < 0 ? i : material);
    const color = type === 0 ? new T.Color(0x2a3d52) : new T.Color().setRGB(rgba[at]!, rgba[at + 1]!, rgba[at + 2]!, T.SRGBColorSpace);
    const mesh = new T.Mesh(shape, new T.MeshLambertMaterial({ color }));
    mesh.matrixAutoUpdate = false;
    if (type === 0) {
      const grid = new T.GridHelper(10, 50, 0x8a93a6, 0x3d5266).rotateX(Math.PI / 2);
      grid.position.z = 0.0005;
      mesh.add(grid);
    }
    shapes.push([i, mesh]);
    scene.add(mesh);
  }

  const place = (object: T.Object3D, position: ArrayLike<number>, turn: ArrayLike<number>, i: number) => {
    const [p, r] = [3 * i, 9 * i];
    object.matrix.set(
      turn[r]!, turn[r + 1]!, turn[r + 2]!, position[p]!,
      turn[r + 3]!, turn[r + 4]!, turn[r + 5]!, position[p + 1]!,
      turn[r + 6]!, turn[r + 7]!, turn[r + 8]!, position[p + 2]!,
      0, 0, 0, 1,
    );
    object.matrixWorldNeedsUpdate = true;
  };

  // Distance along the view axis, in metres; the clear colour leaves 0, which means no reading.
  const distance = new T.ShaderMaterial({
    vertexShader: 'varying float z; void main() { vec4 p = modelViewMatrix * vec4(position, 1.0); z = -p.z; gl_Position = projectionMatrix * p; }',
    fragmentShader: 'varying float z; void main() { gl_FragColor = vec4(z, 0.0, 0.0, 1.0); }',
  });
  const target = new T.WebGLRenderTarget(WIDTH, HEIGHT, { type: T.FloatType });
  const pixels = new Float32Array(WIDTH * HEIGHT * 4);
  const depth = new Uint16Array(WIDTH * HEIGHT);

  return {
    /** Pinhole intrinsics of both images, as CameraInfo's `k`. */
    k() {
      const f = HEIGHT / 2 / Math.tan((model.cam_fovy[camera]! * Math.PI) / 360);
      return [f, 0, WIDTH / 2, 0, f, HEIGHT / 2, 0, 0, 1];
    },
    async capture() {
      for (const [i, mesh] of shapes) place(mesh, data.geom_xpos, data.geom_xmat, i);
      // MuJoCo's camera looks down -z with y up, as three's does.
      place(lens, data.cam_xpos, data.cam_xmat, camera);

      scene.overrideMaterial = distance;
      scene.background = null;
      renderer.setRenderTarget(target);
      renderer.setClearColor(0x000000, 0);
      renderer.render(scene, lens);
      renderer.readRenderTargetPixels(target, 0, 0, WIDTH, HEIGHT, pixels);
      for (let y = 0; y < HEIGHT; y++) {
        for (let x = 0; x < WIDTH; x++) depth[y * WIDTH + x] = Math.round(1000 * pixels[4 * ((HEIGHT - 1 - y) * WIDTH + x)]!);
      }

      scene.overrideMaterial = null;
      scene.background = sky;
      renderer.setRenderTarget(null);
      renderer.render(scene, lens);
      const jpeg = canvas.convertToBlob({ type: 'image/jpeg', quality: 0.75 });
      return {
        color: new Uint8Array(await (await jpeg).arrayBuffer()),
        depth: await compressedDepth(WIDTH, HEIGHT, depth),
      };
    },
  };
}
