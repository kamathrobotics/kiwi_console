// The Map card: /map as it is built, in a small view of its own, with the robot on it (as duck_deck does).
import { mapLabel } from './state.ts';
import { topic } from './ns.ts';
import {
  ConeGeometry, DataTexture, GridHelper, Mesh, MeshBasicMaterial, NearestFilter, PerspectiveCamera,
  PlaneGeometry, Scene, SRGBColorSpace, Vector3, WebGLRenderer,
} from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { strToU8, zipSync } from 'three/addons/libs/fflate.module.js';
import { QoS, type Node } from 'zenoh-ros-web/ros';

export interface Grid {
  info: { resolution: number; width: number; height: number; origin: { position: { x: number; y: number }; orientation: { z?: number; w: number } } };
  data: ArrayLike<number>;
}
export interface MapPose { x: number; y: number; heading: number }
const yawOf = ({ z = 0, w }: { z?: number; w: number }) => 2 * Math.atan2(z, w);

/** Row zero is the lowest map Y: texture order. Unknown cells stay clear. */
function paint({ data }: Grid): Uint8Array<ArrayBuffer> {
  const pixels = new Uint8Array(data.length * 4);
  for (let i = 0; i < data.length; i++) {
    const v = data[i]!;
    if (v >= 0) pixels.set(v >= 50 ? [255, 132, 52, 245] : [43, 185, 186, 115], i * 4);
  }
  return pixels;
}

/** The map as map_server reads it: a PGM, whose first row is the highest map Y, and its YAML. */
export function mapFiles({ info, data }: Grid, name: string) {
  const { width, height, resolution, origin } = info;
  const head = strToU8(`P5\n${width} ${height}\n255\n`);
  const pgm = new Uint8Array(head.length + width * height);
  pgm.set(head);
  for (let i = 0; i < width * height; i++) {
    const v = data[i]!;
    pgm[head.length + (height - 1 - Math.floor(i / width)) * width + (i % width)] = v < 0 ? 205 : v >= 50 ? 0 : 254;
  }
  const yaml = `image: ${name}.pgm\nmode: trinary\nresolution: ${resolution}\n` +
    `origin: [${origin.position.x}, ${origin.position.y}, ${yawOf(origin.orientation)}]\n` +
    'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n';
  return { [`${name}.pgm`]: pgm, [`${name}.yaml`]: strToU8(yaml) };
}

/** Hands a file to the browser's downloads. */
export function download(blob: Blob, name: string) {
  const link = document.createElement('a');
  link.href = URL.createObjectURL(blob);
  link.download = name;
  link.click();
  setTimeout(() => URL.revokeObjectURL(link.href), 1000);
}

/** The map as a picture, one pixel per cell, highest map Y at the top. */
async function picture(grid: Grid) {
  const { width, height } = grid.info;
  const canvas = new OffscreenCanvas(width, height);
  const pen = canvas.getContext('2d')!;
  const image = pen.createImageData(width, height);
  for (let i = 0; i < width * height; i++) {
    const v = grid.data[i]!;
    image.data.set(v < 0 ? [11, 14, 19, 255] : v >= 50 ? [255, 132, 52, 255] : [43, 185, 186, 255], 4 * ((height - 1 - Math.floor(i / width)) * width + (i % width)));
  }
  pen.putImageData(image, 0, 0);
  return new Uint8Array(await (await canvas.convertToBlob()).arrayBuffer());
}

export function startMapCard(
  node: Node,
  pose: () => Promise<MapPose>,
  mode: () => 'mapping' | 'localization' | 'switching',
) {
  const card = document.getElementById('mapCard') as HTMLDetailsElement;
  const canvas = document.getElementById('map2d') as HTMLCanvasElement;
  const save = document.getElementById('downloadMap') as HTMLButtonElement;

  const renderer = new WebGLRenderer({ canvas, antialias: true, alpha: true });
  const scene = new Scene();
  const eye = new PerspectiveCamera(45, 1.6, 0.05, 80);
  eye.up.set(0, 0, 1);
  eye.position.set(-2.2, 0, 3.2);
  const orbit = new OrbitControls(eye, canvas);
  Object.assign(orbit, { minDistance: 0.5, maxDistance: 30, maxPolarAngle: Math.PI / 2 - 0.03 });

  const floor = new GridHelper(20, 40, 0x343c46, 0x222a34);
  floor.rotation.x = Math.PI / 2;
  floor.position.z = -0.005;
  const material = new MeshBasicMaterial({ transparent: true, depthWrite: false });
  const sheet = new Mesh(new PlaneGeometry(1, 1), material);
  sheet.visible = false;
  const robot = new Mesh(new ConeGeometry(0.09, 0.26, 16), new MeshBasicMaterial({ color: 0xff2689 }));
  robot.visible = false;
  scene.add(floor, sheet, robot);

  let last: Grid | undefined;
  /** What localization_monitor_node on the robot says. */
  let fix = '';
  node.createSubscription<{ data: string }>(topic('/localization_state'), 'std_msgs/msg/String', ({ data }) => (fix = data), { qos: QoS.transientLocal });

  const badge = document.getElementById('mapBadge')!;
  let wasLost = false;
  function label() {
    const now = mode();
    // The page learns of a switch back a moment after the robot does.
    const state = now !== 'localization' ? now : fix === 'localized' || fix === 'lost' || fix === 'mapping' ? fix : 'localizing';
    if (state === 'lost') wasLost = true;
    else if (state !== 'localizing') wasLost = false;
    badge.textContent = mapLabel(state, wasLost);
    badge.dataset.state = state;
  }
  setInterval(label, 200);
  node.createSubscription<Grid>(topic('/map'), 'nav_msgs/msg/OccupancyGrid', (grid) => {
    const { width, height, resolution, origin } = grid.info;
    if (!width || !height || grid.data.length !== width * height) return;
    // Opens by itself for the first map, and stays as the user leaves it after that.
    if (!last) card.open = true;
    // The message's data does not outlive the callback.
    last = { info: grid.info, data: Int8Array.from(grid.data) };
    material.map?.dispose();
    material.map = new DataTexture(paint(last), width, height);
    Object.assign(material.map, { colorSpace: SRGBColorSpace, magFilter: NearestFilter, needsUpdate: true });
    material.needsUpdate = true;
    const yaw = yawOf(origin.orientation);
    const w = width * resolution;
    const h = height * resolution;
    sheet.position.set(origin.position.x + (Math.cos(yaw) * w - Math.sin(yaw) * h) / 2, origin.position.y + (Math.sin(yaw) * w + Math.cos(yaw) * h) / 2, 0);
    sheet.rotation.z = yaw;
    sheet.scale.set(w, h, 1);
    sheet.visible = true;
    save.disabled = false;
  }, { qos: QoS.transientLocal });

  const here = new Vector3();
  let busy = false;
  // ponytail: ten frames a second is plenty for a map; draw on change if it shows on the Deck's battery.
  setInterval(async () => {
    if (busy || document.hidden || !card.open || !canvas.clientWidth) return;
    busy = true;
    try {
      const { x, y, heading } = await pose();
      // The view travels with the robot, and keeps the angle and zoom that were chosen.
      const move = here.set(x, y, 0).sub(orbit.target);
      orbit.target.add(move);
      eye.position.add(move);
      robot.position.set(x, y, 0.13);
      robot.rotation.z = heading - Math.PI / 2; // a cone points along +y
      robot.visible = true;
    } catch {
      // TF has not reported the frames yet.
    } finally {
      busy = false;
    }
    orbit.update();
    renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    renderer.setSize(canvas.clientWidth, canvas.clientHeight, false);
    eye.aspect = canvas.clientWidth / canvas.clientHeight;
    eye.updateProjectionMatrix();
    renderer.render(scene, eye);
  }, 100);

  save.addEventListener('click', async () => {
    const grid = last;
    if (!grid) return;
    const files = { ...mapFiles(grid, 'kiwi_map'), 'kiwi_map.png': await picture(grid) };
    download(new Blob([zipSync(files) as Uint8Array<ArrayBuffer>], { type: 'application/zip' }), 'kiwi_map.zip');
  });
}
