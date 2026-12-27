import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync, readdirSync } from 'node:fs';
import loadMujoco from '@mujoco/mujoco';
import { createPhysics } from '../src/sim/physics.ts';
import { createMap, createNavigator, monitor, scanPoints } from '../src/sim/nav.ts';
import { intersects } from '../src/sim/bus.ts';
import { compressedDepth } from '../src/sim/png.ts';
import { decodePng16 } from '../src/depth.ts';

const file = (path: string) => new URL(`../public/${path}`, import.meta.url);
const meshes = 'share/lekiwi_description/meshes';

test('the simulated Kiwi drives forward and its sensors see the arena', async () => {
  const sim = createPhysics(await loadMujoco(), readFileSync(file('sim/arena.xml'), 'utf8'),
    Object.fromEntries(readdirSync(file(meshes)).map((name) => [name, readFileSync(file(`${meshes}/${name}`))])));
  sim.step(1, { vx: 0, vy: 0, wz: 0 });
  const still = sim.state();
  const scan = sim.scan();
  assert.equal(scan.length, 360);
  // Ray 90 points left, as a LaserScan counts angles.
  const left = sim.mujoco.mj_name2id(sim.model, sim.mujoco.mjtObj.mjOBJ_SITE.value, 'lidar-90');
  assert.ok(sim.data.site_xmat[9 * left + 5]! > 0.99);
  const seen = [...scan].filter(Number.isFinite);
  assert.ok(Math.min(...seen) > 0.3, `the scan must not see the robot: ${Math.min(...seen)}`);
  assert.ok(Math.max(...seen) < 4, 'the walls close the arena');
  assert.equal(sim.tof().length, 0, 'the ToF faces up, and the arena has no ceiling');
  const started = performance.now();
  sim.step(2, { vx: 0.15, vy: 0, wz: 0 });
  console.log(`2 s of physics in ${Math.round(performance.now() - started)} ms`);
  const { velocity } = sim.state();
  assert.ok(velocity.x > 0.1 && velocity.x < 0.2, `reports ${velocity.x} m/s`);
  const moved = sim.state().x - still.x;
  assert.ok(moved > 0.2 && moved < 0.35, `moved ${moved} m`);
});

test('key expressions match as the router matches them', () => {
  assert.ok(intersects('@ros2_lv/0/**', '@ros2_lv/0/ab/1/2/MP/%/%/node'));
  assert.ok(intersects('0/scan/*/RIHS', '0/scan/sensor_msgs::msg::dds_::LaserScan_/RIHS'));
  assert.ok(!intersects('0/scan/*', '0/tf/type'));
});

test('a depth image survives the simulation PNG and the page decoder', async () => {
  const depth = Uint16Array.from({ length: 12 }, (_, i) => i * 1000);
  const image = await decodePng16((await compressedDepth(4, 3, depth)).subarray(12));
  assert.deepEqual([image.width, image.height, [...image.data]], [4, 3, [...depth]]);
});

test('the simulated Kiwi maps the arena, navigates round an obstacle and stops short of a wall', async () => {
  const sim = createPhysics(await loadMujoco(), readFileSync(file('sim/arena.xml'), 'utf8'),
    Object.fromEntries(readdirSync(file(meshes)).map((name) => [name, readFileSync(file(`${meshes}/${name}`))])));
  sim.step(1, { vx: 0, vy: 0, wz: 0 });
  const map = createMap();
  const navigator = createNavigator(map.cells);
  const look = () => {
    const at = sim.state();
    const points = scanPoints(sim.scan());
    map.add(at, points);
    navigator.observe(at, points);
    return points;
  };
  look();
  let status = 0;
  const drive = () => {
    for (let t = 0; navigator.active && t < 900; t++) {
      look();
      sim.step(0.1, navigator.step(sim.state(), t / 10));
    }
    return sim.state();
  };
  // Behind a slalom bollard, at (1.2, -0.4).
  navigator.goTo({ x: 1.6, y: -0.4, yaw: Math.PI / 2 }, (s) => (status = s));
  const at = drive();
  assert.equal(status, 4, `ended at ${at.x}, ${at.y}`);
  assert.ok(Math.hypot(at.x - 1.6, at.y + 0.4) < 0.12 && Math.abs(at.yaw - Math.PI / 2) < 0.2, `ended at ${at.x}, ${at.y}, ${at.yaw}`);
  navigator.goTo({ x: 3, y: 0, yaw: 0 }, (s) => (status = s + 20));
  drive();
  assert.equal(status, 26, 'a goal outside the walls is given up after the recoveries');

  const wall = Array.from({ length: 20 }, (_, i): [number, number] => [0.25, -0.1 + i * 0.01]);
  const slowed = monitor({ vx: 0.2, vy: 0, wz: 0 }, wall);
  assert.equal(slowed.action, 3);
  assert.ok(slowed.command.vx < 0.15);
  assert.equal(monitor({ vx: -0.2, vy: 0, wz: 0 }, wall).action, 0);

  // Driving into the wall for 30 s stops short of it, and the robot can still back away.
  let near = wall;
  for (let i = 0; i < 300; i++) {
    const moved = monitor({ vx: 0.2, vy: 0, wz: 0 }, near).command.vx * 0.1;
    near = near.map(([x, y]): [number, number] => [x - moved, y]);
  }
  assert.ok(near[0]![0] > 0.17, 'the wall stays outside the footprint');
  assert.equal(monitor({ vx: -0.2, vy: 0, wz: 0 }, near).command.vx, -0.2);
});
