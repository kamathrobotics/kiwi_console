import { nearArcs } from '../src/state.ts';
import { steady } from '../src/state.ts';
import { mapLabel, reading } from '../src/state.ts';
import { fromRobot, toRobot } from '../src/view.ts';
import { blocked } from '../src/state.ts';
import { mapFiles } from '../src/mapcard.ts';
import { fileName } from '../src/capture.ts';
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { CommandGate, LIMITS, ZERO, keyAxes, toTwist } from '../src/drive.ts';
import { JoyGate, toJoy } from '../src/joy.ts';
import { TfBuffer } from 'zenoh-ros-web/viz';
import { attachTargetToBase } from '../src/attach.ts';
import { actionFor, defaultKeys, loadKeys } from '../src/keys.ts';
import { padCloud } from '../src/cloud.ts';
import { pick, robotsIn } from '../src/ns.ts';
import { features } from '../src/stack.ts';
import { routerUrl, validAddress, connectFailure, readManager, activeEntry, guardReport, toggleTracker, type SetBoolEvent } from '../src/state.ts';

test('the gamepad becomes Joy in the robot order, one sender at a time', () => {
  const pad = (down: number[] = [], axes = [0, 0, 0, 0]) => ({ axes, buttons: Array.from({ length: 17 }, (_, i) => ({ pressed: down.includes(i) })) });
  const joy = toJoy(pad([4, 9], [0.5, -1, -0.25, 0])); // L1 and Menu: Menu sends nothing
  assert.deepEqual(joy.axes, [-0.5, 1, 0.25, 0]);
  assert.deepEqual(joy.buttons.flatMap((b, i) => (b ? [i] : [])), [9]);
  const gate = new JoyGate();
  assert.equal(gate.next(false, pad([4])), null, 'a held button waits for release');
  assert.ok(gate.next(false, pad()));
  assert.ok(gate.next(false, pad([4])));
  assert.deepEqual(gate.next(true, pad([4]))!.buttons, toJoy(pad()).buttons, 'yields with one release');
  assert.equal(gate.next(true, pad([4])), null);
});

test('commands never exceed the limits, on a diagonal or with bad input', () => {
  const t = toTwist({ x: 5, y: 5, turn: -9 });
  assert.ok(Math.hypot(t.vx, t.vy) <= LIMITS.linear + 1e-9);
  assert.equal(t.wz, -LIMITS.angular);
  assert.equal(toTwist({ x: NaN, y: 0, turn: 0 }).vx, 0);
});

test('keys: opposite keys cancel, no drive key means no command', () => {
  assert.equal(keyAxes(new Set(['shift'])), null);
  assert.deepEqual(keyAxes(new Set(['forward', 'back', 'turnLeft'])), { x: 0, y: 0, turn: 1 });
});

test('release sends three zeros and then nothing', () => {
  const gate = new CommandGate();
  assert.equal(gate.next(null), null);
  const go = { vx: 0.1, vy: 0, wz: 0 };
  assert.equal(gate.next(go), go);
  assert.deepEqual([gate.next(null), gate.next(null), gate.next(null)], [ZERO, ZERO, ZERO]);
  assert.equal(gate.next(null), null);
});

test('toggle state changes only on a successful response', () => {
  const track = toggleTracker();
  const event = (type: number, n: number, data?: boolean, ok?: boolean): SetBoolEvent => ({
    info: { event_type: type, client_gid: [1, 2], sequence_number: BigInt(n) },
    request: data === undefined ? [] : [{ data }],
    response: ok === undefined ? [] : [{ success: ok }],
  });
  assert.equal(track(event(1, 1, true)), undefined);
  assert.equal(track(event(2, 1, undefined, true)), true);
  track(event(1, 2, false));
  assert.equal(track(event(2, 2, undefined, false)), undefined);
  assert.equal(track(event(2, 3, undefined, true)), undefined);
});

test('router address: query, then saved, then page host', () => {
  assert.equal(routerUrl('?router=wss://a:1', 'ws://b:2', 'x'), 'wss://a:1');
  assert.equal(routerUrl('', 'ws://b:2', 'x'), 'ws://b:2');
  assert.equal(routerUrl('?router=http://bad', null, 'localhost'), 'ws://kiwi:7582');
  assert.equal(routerUrl('', null, 'robot.lan'), 'ws://robot.lan:7582');
});

test('a typed robot address becomes a router URL', () => {
  assert.equal(routerUrl('', '100.64.0.1', 'localhost'), 'ws://100.64.0.1:7582');
  assert.equal(routerUrl('', null, 'kiwi.kamathrobotics.com'), 'ws://kiwi:7582');
  for (const bad of ['my robot', 'http://kiwi', 'ws://', 'a/b']) assert.equal(validAddress(bad), false, bad);
  for (const good of ['kiwi', '10.0.0.2:7582', 'wss://kiwi.example']) assert.equal(validAddress(good), true, good);
  assert.match(connectFailure('ws://kiwi:7582', true, 'x'), /"kiwi" is blocked/);
  assert.match(connectFailure('ws://10.0.0.2:7582', true, 'timed out'), /timed out.*local network access/);
  assert.doesNotMatch(connectFailure('ws://kiwi:7582', false, 'timed out'), /blocks|local network access/);
  assert.equal(routerUrl('', 'kiwi:9000', 'localhost'), 'ws://kiwi:9000');
  assert.equal(routerUrl('', 'ws://a:1', 'localhost'), 'ws://a:1');
});

test('keys: defaults are unique, and a broken or doubled save falls back to them', () => {
  const keys = defaultKeys();
  assert.equal(new Set(Object.values(keys)).size, Object.keys(keys).length);
  assert.equal(actionFor(keys, ' '), 'estop');
  assert.equal(loadKeys('{"estop":"x"}').estop, 'x');
  assert.deepEqual(loadKeys('{"estop":"w"}'), keys);
  assert.deepEqual(loadKeys('nonsense'), keys);
});

test('stack: a feature shows only with what it needs in the graph', () => {
  const graph = {
    published: new Set(['/map', '/gemini2/depth/image_raw/compressedDepth']),
    subscribed: new Set<string>(),
    services: new Set(['/record_waypoint']),
    actions: new Set<string>(),
  };
  assert.deepEqual([...features(graph)].sort(), ['depth', 'map', 'waypoints']);
});

test('tf: the target stays on the body while it drives, and lets go when its parent is the map', () => {
  attachTargetToBase();
  const tf = new TfBuffer();
  const still = { x: 0, y: 0, z: 0, w: 1 };
  const message = (parent: string, child: string, ms: number, x: number) =>
    ({ header: { stamp: { sec: 100, nanosec: ms * 1e6 }, frame_id: parent }, child_frame_id: child, transform: { translation: { x, y: 0, z: 0 }, rotation: still } });
  tf.addMessage({ transforms: [message('base_footprint', 'nav2_target', 0, 0), message('odom', 'base_footprint', 0, 0), message('odom', 'base_footprint', 66, 0.5)] });
  assert.equal(tf.lookup('odom', 'nav2_target').translation.x, 0.5);
  tf.addMessage({ transforms: [message('odom', 'nav2_target', 80, 2)] });
  tf.addMessage({ transforms: [message('odom', 'base_footprint', 99, 0.7)] });
  assert.equal(tf.lookup('odom', 'nav2_target').translation.x, 2);
});

test('mode and e-stop block only the controls that cannot work', () => {
  assert.ok(blocked('send', { auto: false }) && blocked('cancel', {}));
  assert.ok(!blocked('send', { auto: true }) && !blocked('goal', { auto: false }));
  assert.ok(blocked('goal', { estop: true }) && blocked('navigate', { estop: true }));
  assert.ok(!blocked('patrol', { estop: true, patrol: true }) && !blocked('estop', { estop: true }));
});

test('the downloaded map has the highest map row first, and unknown stays unknown', () => {
  const grid = { info: { resolution: 0.05, width: 2, height: 2, origin: { position: { x: -1, y: -2 }, orientation: { w: 1 } } }, data: [0, 100, -1, 0] };
  const files = mapFiles(grid, 'm');
  assert.deepEqual([...files['m.pgm']!.slice(-4)], [205, 254, 254, 0]);
  assert.match(new TextDecoder().decode(files['m.yaml']), /origin: \[-1, -2, 0\]/);
});

test('captures are named by local time', () => {
  assert.equal(fileName('jpg', new Date(2026, 0, 2, 3, 4, 5)), 'kiwi_2026-01-02_03-04-05.jpg');
});

test('a namespaced robot is found, and never guessed among several', () => {
  assert.deepEqual(robotsIn(['/b/emergency_stop', '/a/emergency_stop', '/save_map']), ['a', 'b']);
  assert.deepEqual(robotsIn(['/emergency_stop']), ['']);
  assert.equal(pick(['a'], null), 'a');
  assert.equal(pick(['a', 'b'], null), '');
  assert.equal(pick(['a', 'b'], 'b'), 'b');
  const graph = { published: new Set(['/tf', '/a/scan']), subscribed: new Set<string>(), services: new Set<string>(), actions: new Set<string>() };
  assert.deepEqual([...features(graph, 'a')].sort(), ['lidar', 'view']);
});

test('a growing cloud keeps one buffer size until it outgrows it', () => {
  const pad = padCloud();
  const cloud = (width: number) => ({ width, height: 1, point_step: 12, row_step: width * 12, data: new Uint8Array(width * 12) });
  const size = (width: number) => pad(cloud(width)).data.length;
  assert.deepEqual([size(10), size(8), size(15)], [180, 180, 180]);
  assert.equal(size(16), 288);
});

test('Initial pose is for AMCL only', () => {
  const graph = (services: string[]) => ({ published: new Set<string>(), subscribed: new Set(['/initialpose']), services: new Set(services), actions: new Set<string>() });
  assert.ok(features(graph([])).has('amcl'));
  assert.ok(!features(graph(['/localization', '/clear_map'])).has('amcl'));
});

test('a kept view shows another robot from the same side and distance', () => {
  const robot = { x: 1, y: 2, z: 0, heading: Math.PI / 2 };
  const view = { distance: 3, pitch: 0.5, scale: 80, yaw: -Math.PI / 2, target: { x: 1, y: 3, z: 0 } };
  const kept = fromRobot(view, robot, false, false);
  const there = toRobot(kept, { x: 0, y: 0, z: 0, heading: 0 });
  // One metre ahead of the robot and looking from behind, as before.
  assert.ok(Math.abs(there.target.x - 1) < 1e-9 && Math.abs(there.target.y) < 1e-9);
  assert.ok(Math.abs(Math.abs(there.yaw) - Math.PI) < 1e-9);
  assert.equal(kept.distance, 3);
  // While following, the focal point is the robot itself.
  assert.deepEqual(toRobot(fromRobot(view, robot, false, true), robot).target, { x: 1, y: 2, z: 0 });
});

test('the launch manager report gives entries, choices and guard warnings', () => {
  const status = (name: string, hardware_id: string, message: string, values: Record<string, string>[] | [string, string][]) =>
    ({ name, hardware_id, message, values: (values as [string, string][]).map(([key, value]) => ({ key, value })) });
  const manager = readManager([
    status('mapping', 'entry', 'stopped', [['state', 'stopped']]),
    status('amcl', 'entry', 'ended by itself with code 1', [['state', 'stopped'], ['value:map_name', ''], ['choice:map_name', 'studio'], ['choice:map_name', 'livingroom']]),
    status('battery', 'guard', 'warn', [['value', '0.2'], ['on_unknown', 'warn']]),
  ]);
  assert.equal(activeEntry(manager), undefined);
  assert.deepEqual(manager.entries[1].choices, { map_name: ['studio', 'livingroom'] });
  assert.equal(manager.entries[1].problem, 'ended by itself with code 1');
  assert.deepEqual(guardReport(manager.guards), { level: 1, text: 'Battery low: 20%.' });
});

test('a guard blocks, is unknown or says nothing', () => {
  const guard = (level: 'ok' | 'block' | 'unknown', onUnknown = 'warn') => ({ name: 'battery', level, value: 0.05, onUnknown, data: {} });
  assert.deepEqual(guardReport([guard('block')]), { level: 2, text: 'Battery critical: 5%.' });
  assert.deepEqual(guardReport([guard('unknown')]), { level: 1, text: 'Battery unknown.' });
  assert.deepEqual(guardReport([guard('unknown', 'ignore')]), { level: 0, text: '' });
  assert.deepEqual(guardReport([guard('ok')]), { level: 0, text: '' });
});

test('a stack started outside the manager says whether it can be stopped', () => {
  const entry = (values: [string, string][]) => readManager([{ name: 'mapping', hardware_id: 'entry', message: 'external', values: values.map(([key, value]) => ({ key, value })) }]).entries[0];
  assert.equal(entry([['state', 'external'], ['stoppable', 'true']]).stoppable, true);
  assert.equal(entry([['state', 'external']]).stoppable, false);
});

test('with the stack off, the launch manager says which namespace the robot has', () => {
  assert.deepEqual(robotsIn(['/robot1/launch_manager/stop']), ['robot1']);
  assert.deepEqual(robotsIn(['/launch_manager/stop', '/robot1/emergency_stop']), ['robot1']);
});

test('a guard carries the extra fields the launch manager reports', () => {
  const [guard] = readManager([{ name: 'battery', hardware_id: 'guard', message: 'ok',
    values: [{ key: 'value', value: '0.6' }, { key: 'data:power_supply_status', value: '1' }] }]).guards;
  assert.deepEqual(guard!.data, { power_supply_status: '1' });
});

test('a battery that cannot be read gives no value', () => {
  assert.equal(reading(undefined, null, NaN), undefined);
  assert.equal(reading(NaN, 0), 0);
});

test('localizing after lost is relocalizing', () => {
  assert.equal(mapLabel('localizing', false), 'Localizing');
  assert.equal(mapLabel('localizing', true), 'Relocalizing');
  assert.equal(mapLabel('lost', true), 'Lost');
});

test('a jumping reading moves slowly, a large step at once', () => {
  assert.equal(steady(undefined, 11.3), 11.3);
  assert.ok(Math.abs(steady(11.3, 11.1)! - 11.296) < 1e-9);
  assert.equal(steady(11.3, 12.6), 12.6);
  assert.equal(steady(11.3, undefined), undefined);
});

test('nearArcs marks the side of the ring that faces a near LiDAR point', () => {
  const pose = { translation: { x: 0, y: 0 }, rotation: { x: 0, y: 0, z: 0, w: 1 } };
  const scan = { header: { frame_id: 'laser' }, angle_increment: 0.01, range_min: 0.02, ranges: [0.3, 0.3] };
  assert.equal(nearArcs(scan, pose), 1); // straight ahead
  assert.equal(nearArcs(scan, pose, 0.22), 0); // close, not too close
  assert.equal(nearArcs({ ...scan, ranges: [2, 2] }, pose), 0); // far
  assert.equal(nearArcs({ ...scan, angle_min: Math.PI / 2 }, pose), 1 << 6); // left
});
