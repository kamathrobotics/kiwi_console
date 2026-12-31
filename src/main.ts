import { fromRobot, keepView, keptView, onKeepView, toRobot, type Pose } from './view.ts';
import { createDefaultRegistry, createViewer, type CreatedViewer, type DisplayHandle, type ToolEvent } from 'zenoh-ros-web/viz';
import { CommandGate, toTwist } from './drive.ts';
import { createInput } from './input.ts';
import { connect, type Robot } from './robot.ts';
import { Session } from 'zenoh-ros-web/zenoh';
import { JoyGate } from './joy.ts';
import { createSettings } from './settings.ts';
import { type Action } from './keys.ts';
import type { Manager } from './state.ts';
import { routerUrl, validAddress, blocked, connectFailure, activeEntry, guardReport, reading, steady, nearArcs, ARCS } from './state.ts';
import { CLOUD_TOPIC, DEPTH_TOPIC } from './stack.ts';
import { registerDisplays } from './displays.ts';
import { startSim } from './sim/sim.ts';
import { frame, namespace, topic } from './ns.ts';
import { download, startMapCard } from './mapcard.ts';
import { startCapture } from './capture.ts';
import { twoFinger } from './touch.ts';

const $ = <T extends HTMLElement = HTMLButtonElement>(id: string) => document.getElementById(id) as T;
const query = new URLSearchParams(location.search);
const url = routerUrl(location.search, localStorage.getItem('router'), location.hostname);
const teleopTopic = () => query.get('teleop_topic') ?? topic('/cmd_vel_teleop');
// `?joy_topic=/kiwi_console/joy_test` tries a gamepad without moving the robot.
const joyTopic = () => query.get('joy_topic') ?? topic('/joy');

/** What happened. The page shows no popups: the controls and status lines carry the state. */
export function log(text: string, bad = false) {
  (bad ? console.warn : console.info)(text);
}

/** Runs a robot action and logs the reason when it fails. */
export async function attempt(what: string, run: () => Promise<unknown>) {
  try {
    await run();
  } catch (error) {
    log(`${what}: ${error instanceof Error ? error.message : error}`, true);
  }
}

let noticed = 0;
/** A notice under the header. It closes itself after 10 s. */
function notify(text: string) {
  $('alertText').textContent = text;
  $('alert').hidden = false;
  clearTimeout(noticed);
  noticed = window.setTimeout(() => ($('alert').hidden = true), 10_000);
}

// Robot address form: saved for the next visit; `?router=` still wins.
const form = $<HTMLFormElement>('router');
const settings = createSettings();
const address = form.elements.namedItem('url') as HTMLInputElement;
address.value = new URL(url).port === '7582' ? new URL(url).hostname : url;
const shown = address.value;
// Connected, and the address is the one in use: the button disconnects.
const leaving = () => $('connect').dataset.link === 'on' && address.value.trim() === shown;
// Connected, the address and Disconnect wait behind the pill until it is tapped.
$('linkPill').addEventListener('click', () => {
  form.classList.add('open');
  address.focus();
});
const fold = () => form.classList.remove('open');
document.addEventListener('pointerdown', (event) => { if (!form.contains(event.target as Node)) fold(); });
form.addEventListener('keydown', (event) => { if (event.key === 'Escape') fold(); });
form.addEventListener('submit', (event) => {
  event.preventDefault();
  if (leaving()) {
    // A reload drops the session, the 3D view and their workers in one go. Kept for this tab only.
    sessionStorage.setItem('offline', '1');
    keepView();
    location.reload();
    return;
  }
  const typed = address.value.trim();
  // Left in the field to correct. Empty goes back to the default.
  if (typed && !validAddress(typed)) return notify('Invalid address.');
  sessionStorage.removeItem('offline');
  localStorage.setItem('router', typed);
  keepView();
  location.assign(location.pathname);
});

// A tool button on a card's title line must not also open or close the card.
for (const tools of document.querySelectorAll('.tools')) tools.addEventListener('click', (event) => event.preventDefault());
// One card at a time fills the view.
for (const button of document.querySelectorAll<HTMLButtonElement>('.max')) {
  button.addEventListener('click', () => {
    const card = button.closest('details')!;
    const big = !card.classList.contains('big');
    for (const other of document.querySelectorAll('.max')) {
      other.ariaPressed = 'false';
      other.closest('details')!.classList.remove('big');
    }
    card.open = true;
    card.classList.toggle('big', big);
    button.ariaPressed = String(big);
  });
}

// A bar takes a second line on a narrow screen: what floats between the bars reads their height.
const bars = new ResizeObserver(() => {
  for (const [name, bar] of [['--head', 'header'], ['--foot', 'footer']] as const)
    document.documentElement.style.setProperty(name, `${document.querySelector(bar)!.offsetHeight}px`);
});
for (const bar of document.querySelectorAll('header, footer')) bars.observe(bar);

// Clear view: the panels go, the bars and STOP stay.
$('clean').addEventListener('click', () => ($('clean').ariaPressed = String(document.body.classList.toggle('clean'))));

// Inside shell.html the full screen belongs to the outer page, so that it survives a reload.
const screenDocument = () => (window.frameElement ? window.top! : window).document;
// An iPhone has no full screen for a page.
$('full').hidden = !document.documentElement.requestFullscreen;
$('full').addEventListener('click', () => {
  const page = screenDocument();
  void (page.fullscreenElement ? page.exitFullscreen() : page.documentElement.requestFullscreen());
});

/** Always five characters, so that a sign change does not shift the monospace line (as duck_deck does). */
const speed = (n: number | undefined) => (n === undefined ? '–' : n.toFixed(2).replace('-0.00', '0.00')).padStart(5, '\u00a0');

/** The voltage on screen. It moves slowly, as the raw value jumps with the load. */
let shownVolts: number | undefined;
let view3d: CreatedViewer | undefined;
let ring: { viewer: CreatedViewer; look: string; handle: DisplayHandle } | undefined;
/** The collision monitor shows on the robot itself: its footprint ring. */
async function showMonitor({ monitor: action, scan }: Robot['telemetry']) {
  const viewer = view3d;
  if (!viewer) return;
  // Amber is close, red is too close (5 cm off the footprint's sides) or a stop. Both show whether the
  // monitor acts or not: it says nothing while the robot stands next to a wall.
  const pose = scan && (await viewer.lookupTransform(frame('base_footprint'), scan.header.frame_id).catch(() => undefined));
  let arcs = pose ? nearArcs(scan, pose, action ? 0.4 : 0.3) : 0;
  let stop = pose ? nearArcs(scan, pose, 0.22) : 0;
  // All of the ring where no direction is known: never hide that the monitor acts.
  if (action && !arcs) arcs = (1 << ARCS) - 1;
  if (action === 1) stop = arcs;
  const options = { base: frame('base_footprint'), color: action === undefined ? 0x8a93a6 : 0x35e07c, arcs, stop };
  const look = JSON.stringify(options);
  if (ring?.viewer === viewer && ring.look === look) return;
  // The library cannot change a display's options, so the ring is added again.
  if (ring?.viewer === viewer) ring.handle.remove();
  ring = { viewer, look, handle: viewer.addDisplay('footprint-ring', options) };
}
function showTelemetry(robot: Robot) {
  const manager = stackNow(robot);
  const off = !!manager && !activeEntry(manager);
  // The last values of a stopped stack are not readings any more.
  if (off) {
    delete robot.telemetry.battery;
    delete robot.telemetry.velocity;
    delete robot.telemetry.monitor;
    delete robot.telemetry.scan;
    delete robot.telemetry.plugged;
    for (const name of Object.keys(robot.telemetry.toggles)) delete robot.telemetry.toggles[name as keyof typeof robot.telemetry.toggles];
  }
  const { battery, velocity, toggles } = robot.telemetry;
  const online = robot.session.isOpen;
  $('connect').dataset.link = sim ? 'off' : online ? 'on' : 'wait';
  // 'wait' covers the first connection and a lost one that the session tries again.
  const waiting = $('connect').dataset.link === 'wait' && address.value.trim() === shown;
  $('connect').textContent = leaving() ? 'Disconnect' : waiting ? 'Connecting' : 'Connect';
  $('linkPill').textContent = shown;

  // With the stack off, the manager still reads the battery.
  const guard = manager?.guards.find((g) => g.name === 'battery');
  const cell = guard?.value;
  fromManager = reading(battery?.percentage) === undefined && reading(cell) !== undefined;
  const level = reading(battery?.percentage, cell);
  const percent = level === undefined ? undefined : Math.round(level * 100);
  // BatteryState.power_supply_status: 1 is charging, 4 is full.
  const charging = robot.telemetry.plugged === true || battery?.charging === true
    || (fromManager && ['1', '4'].includes(guard?.data.power_supply_status ?? ''));
  const measured = reading(battery?.voltage, fromManager && guard?.data.voltage ? Number(guard.data.voltage) : undefined);
  const volts = (shownVolts = steady(shownVolts, measured));
  if (!online) offered = new Set();
  driving = { auto: toggles.twist_switch, estop: toggles.emergency_stop, patrol: toggles.waypoint_follow };
  grey();
  // No reading, no symbol.
  $('batt').hidden = percent === undefined && volts === undefined;
  $('batt').querySelector('i')!.hidden = percent === undefined;
  $('battery').hidden = percent === undefined;
  if (percent !== undefined) {
    $('battery').textContent = `${percent}%`;
    $('batt').querySelector('i')!.classList.toggle('charging', charging);
    $('batt').title = charging ? 'Robot battery, charger connected' : 'Robot battery';
    $('batt').classList.toggle('bad', percent < 15);
    $('batt').classList.toggle('warn', percent >= 15 && percent < 30);
    $('batt').querySelector('u')!.style.width = `${percent}%`;
  }
  $('volts').textContent = volts === undefined ? '' : `${volts.toFixed(1)} V`;
  $('vx').textContent = `X ${speed(velocity?.x)} m/s`;
  $('vy').textContent = `Y ${speed(velocity?.y)} m/s`;
  $('turn').textContent = speed(velocity?.wz);
  // No reading, no value: the speeds and the monitor show only once there is something to say.
  $('motion').hidden = !velocity;
  void showMonitor(robot.telemetry);

  showStack(robot);
  $('simTag').hidden = !sim;
  for (const button of $('mode').querySelectorAll('button')) {
    const auto = toggles.twist_switch;
    button.ariaPressed = String(auto !== undefined && (button.dataset.mode === 'auto') === auto);
  }
  const estop = toggles.emergency_stop;
  $('estop').ariaPressed = String(estop === true);
  $('patrol').ariaPressed = String(toggles.waypoint_follow === true);
}

/** The manager's last report, or nothing: no manager, the simulation, or a lost link. */
function stackNow(robot: Robot) {
  const stack = robot.telemetry.stack;
  return !sim && robot.session.isOpen && stack && performance.now() - stack.at < 5000 ? stack : undefined;
}

/** Yes stays off until every menu in the question has a value. */
function checkPick() {
  $<HTMLButtonElement>('askYes').disabled = !$('pick').hidden && [...$('pick').querySelectorAll('select')].some((s) => !s.value);
}

/** A yes or no question. A second question while one is open counts as no. */
function ask(text: string, yes: string, pick = false): Promise<boolean> {
  const dialog = $<HTMLDialogElement>('ask');
  if (dialog.open) return Promise.resolve(false);
  $('askText').textContent = text;
  $('pick').hidden = !pick;
  checkPick();
  $('askYes').textContent = yes;
  dialog.returnValue = '';
  // Not modal: the e-stop stays usable while the question is open.
  dialog.show();
  return new Promise((resolve) => dialog.addEventListener('close', () => resolve(dialog.returnValue === 'yes'), { once: true }));
}

/** E-stop and cancel first; the manager engages the e-stop again before it ends the launch. */
async function stopStack(robot: Robot) {
  const manager = stackNow(robot);
  const active = manager && activeEntry(manager);
  await robot.setBool('emergency_stop', true).catch(() => undefined);
  await robot.cancel().catch(() => undefined);
  await robot.stopStack(active?.state === 'external' ? active.name : undefined).catch((error: Error) => notify(error.message));
}

/** A menu with these items, rebuilt only when they change, so that it does not close while in use. */
function fill(select: HTMLSelectElement, items: [string, string][]) {
  const key = JSON.stringify(items);
  if (select.dataset.items === key) return;
  const chosen = select.value;
  select.dataset.items = key;
  select.replaceChildren(...items.map(([value, text]) => new Option(text, value)));
  if (items.some(([value]) => value === chosen)) select.value = chosen;
}

const words = (name: string) => name.replace(/_name$/, '').replace(/_/g, ' ');

/** The mode menu and one menu per option of the chosen mode, while nothing runs. */
function showMenus(manager: Manager) {
  const mode = $<HTMLSelectElement>('startMode');
  mode.hidden = manager.entries.length < 2;
  fill(mode, manager.entries.map((e) => [e.name, e.name === 'amcl' ? 'AMCL' : words(e.name)[0].toUpperCase() + words(e.name).slice(1)]));
  const entry = manager.entries.find((e) => e.name === mode.value);
  const box = $('startOptions');
  const options = entry ? Object.entries(entry.choices) : [];
  const names = options.map(([name]) => name);
  if (box.dataset.names !== names.join()) {
    box.dataset.names = names.join();
    box.replaceChildren(...names.map((name) => {
      const select = document.createElement('select');
      select.name = name;
      select.setAttribute('aria-label', words(name));
      return select;
    }));
  }
  options.forEach(([, choices], i) => fill(box.children[i] as HTMLSelectElement, [['', `Choose ${words(names[i])}`], ...choices.map((c) => [c, c] as [string, string])]));
}

/** The guard warning already answered: it is asked again only when it gets worse. */
let warned = 0;
const problems = new Map<string, string>();
function showStack(robot: Robot) {
  const manager = stackNow(robot);
  const button = $<HTMLButtonElement>('stack');
  if (!manager) {
    // A robot with no manager never gets the button. A manager that goes silent leaves it in place, off, to say why.
    const lost = !sim && robot.session.isOpen && !!robot.telemetry.stack;
    button.hidden = !lost;
    button.disabled = true;
    button.dataset.state = 'lost';
    if (lost) button.title = 'The launch manager does not answer';
    return;
  }
  button.hidden = false;
  const active = activeEntry(manager);
  const state = active?.state ?? 'stopped';
  button.dataset.state = state;  // the light beside the label
  button.textContent = state === 'stopped' ? 'Start stack' : state === 'stopping' ? 'Stopping…' : 'Stop stack';
  button.disabled = state === 'stopping' || (state === 'external' && !active?.stoppable);
  button.title = state === 'external' ? `Started outside the console${active?.stoppable ? '' : ': stop it there'}` : [active?.name, ...Object.values(active?.running ?? {})].filter(Boolean).join(' · ');
  showMenus(manager);
  if ($<HTMLDialogElement>('ask').open) checkPick();
  for (const entry of manager.entries) {
    if (entry.problem && problems.get(entry.name) !== entry.problem) notify(`${words(entry.name)} ${entry.problem}`);
    problems.set(entry.name, entry.problem);
  }

  const report = guardReport(manager.guards);
  if (!report.level) warned = 0;
  if (state === 'stopped' || state === 'stopping' || report.level <= warned || $<HTMLDialogElement>('ask').open) return;
  warned = report.level;
  if (state === 'external' && !active?.stoppable) return notify(report.text);
  void ask(`${report.text} Stop the robot stack?`, 'Stop stack').then(async (yes) => { if (yes) await stopStack(robot); });
}

function startStackButton(robot: Robot) {
  $('pick').addEventListener('change', () => { showStack(robot); checkPick(); });
  $('stack').addEventListener('click', () => void (async () => {
    const manager = stackNow(robot);
    if (!manager) return;
    if (activeEntry(manager)) {
      if (await ask('Stop the robot stack? The robot stops first.', 'Stop stack')) await stopStack(robot);
      return;
    }
    const report = guardReport(manager.guards);
    if (report.level === 2) return notify(report.text);
    if (!(await ask(`${report.text} Start the robot stack? Clear the space around Kiwi.`.trim(), 'Start stack', true))) return;
    const entry = $<HTMLSelectElement>('startMode').value;
    const options = Object.fromEntries([...$('startOptions').querySelectorAll('select')].map((s) => [s.name, s.value]));
    // Asked already at the start: ask again only when it gets worse.
    warned = report.level;
    await robot.startStack(entry, options).catch((error: Error) => notify(error.message));
  })());
}

/** True when the running stack has no use for this element. */
const absent = (el: Element) => el.closest('[inert]') !== null;

let offered: ReadonlySet<string> = new Set();
let fromManager = false;
let driving: Parameters<typeof blocked>[1] = {};
/** Hides each control whose feature the stack lacks, and greys out one that cannot work in this mode. */
function grey() {
  for (const el of document.querySelectorAll<HTMLElement>('[data-needs], #navigate')) {
    const need = el.dataset.needs;
    const missing = !!need && !offered.has(need) && !(need === 'battery' && fromManager);
    el.inert = missing || blocked(el.id, driving);
    // The e-stop always shows. The map stays while a switch takes /map away for a moment.
    el.toggleAttribute('data-absent', missing && el.id !== 'estop' && !(need === 'map' && offered.has('localize')));
  }
}

const share = new URL('share/lekiwi_description', document.baseURI).href;
/** Occupancy colours: floor to wall by cost, unknown cells left clear. A table, because it crosses into the worker. */
function mapLut(floor: number[], wall: number[]) {
  const lut = new Uint8Array(256 * 4);
  for (let value = 0; value <= 100; value++) {
    const t = Math.min(1, Math.max(0, (value - 25) / 40));
    lut.set([...floor.map((c, i) => Math.round(c + (wall[i]! - c) * t)), 255], value * 4);
  }
  return { lut };
}
const MAP_LUT = mapLut([26, 34, 46], [98, 114, 136]);

const COSTMAP = { scheme: 'costmap', alpha: 0.3 };

// Once for the page: the canvas outlives a reconnect.
twoFinger($('scene'));

/** The distance colour scale of the ToF and depth points. */
const BY_DISTANCE = { colorBy: 'axis', axis: 'z', min: 0.3, max: 4, colormap: 'turbo' };

// The library asks for latched markers; Kiwi publishes the target volatile, and the two never match.
const VOLATILE = { reliability: 'reliable', durability: 'volatile', history: 'keep_last', depth: 10 };
/** Always drawn when TF has them: axes 0.16 m long, with these names. */
const frames = () => ({
  frames: ['map', 'odom', 'base_link', 'nav2_target'].map(frame),
  rename: { base_link: '', nav2_target: 'target' },  // the model shows the base
  axesLength: 0.16,
  showLinks: false,
  nameSize: 0.07,
  nameColor: 0xfff4da,
});
/** Always in the 3D view: a touchscreen has no room for a switch each. */
const sceneDisplays = (): [string, Record<string, unknown>][] => [
  ['grid', { color: 0x253246, cells: 20, cellSize: 0.5 }],
  // 'joint-states' hangs every link from the root. Through TF, a wheel (20 Hz joint) takes an older body pose
  // than the body (30 Hz), so it trails behind while the robot drives.
  ['robot-model', { packageUrls: { lekiwi_description: share }, mode: 'joint-states', topic: topic('/robot_description'), jointStatesTopic: topic('/joint_states'), tfPrefix: frame('') }],
  ['path', { topic: topic('/plan'), color: 0xff3d8b }],
  ['named-frames', frames()],
  ['marker-array', { topic: topic('/waypoint_markers') }],
  ['marker', { topic: topic('/nav2_target_marker'), qos: VOLATILE }],
];
/** The layers with a checkbox in the View card, which holds the start state. One box can hold several displays. */
/** The 3D maps, by height above the floor. Starts below it, so that low cells are not the dark end of the scale. */
const BY_HEIGHT = { colorBy: 'axis', axis: 'z', min: -0.5, max: 2, colormap: 'turbo' };
const layers = (): Record<string, [string, Record<string, unknown>][]> => ({
  Map: [['map', { topic: topic('/map'), scheme: MAP_LUT }]],
  // Nav2's costs, and the keep-out zones it plans around. Unticked in Teleop, where Nav2 does not drive.
  Costmap: [
    ['map', { ...COSTMAP, topic: topic('/global_costmap/costmap'), layer: 1, z: 0.01 }],
    ['map', { ...COSTMAP, topic: topic('/local_costmap/costmap'), layer: 2, z: 0.02 }],
    ['map', { ...COSTMAP, topic: topic('/keepout_filter_mask'), layer: 3, z: 0.03 }],
  ],
  LiDAR: [['laser-scan', { topic: topic('/scan'), color: 0xffe600, size: 6 }]],
  ToF: [['growing-cloud', { topic: topic('/tof/pointcloud'), size: 6, ...BY_DISTANCE }]],
  'Depth map': [['growing-cloud', { topic: topic('/depth_costmap/octomap_point_cloud_centers'), size: 5, ...BY_HEIGHT }]],
  'Ceiling map': [['growing-cloud', { topic: topic('/ceiling_costmap/octomap_point_cloud_centers'), size: 5, ...BY_HEIGHT }]],
});

/** Returns a function that adds or removes the displays. A hidden page draws nothing, so it holds none and reads nothing. */
function toggled(viewer: CreatedViewer, displays: [string, Record<string, unknown>][], wanted: () => boolean) {
  let handles: DisplayHandle[] = [];
  const set = () => {
    const on = !document.hidden && wanted();
    if (on && !handles.length) handles = displays.map((display) => viewer.addDisplay(...display));
    else if (!on) handles.splice(0).forEach((handle) => handle.remove());
  };
  document.addEventListener('visibilitychange', set);
  set();
  return set;
}

function addLayers(viewer: CreatedViewer) {
  for (const box of document.querySelectorAll<HTMLInputElement>('[data-layer]')) {
    const set = toggled(viewer, layers()[box.dataset.layer!]!, () => box.checked && !absent(box));
    const update = () => {
      set();
    };
    box.addEventListener('change', update);
    document.addEventListener('stack', update);
    update();
  }
}

/** The camera's points: coloured by distance, in the camera colours, or off. One cloud, so the two boxes exclude each other. */
function addCloud(viewer: CreatedViewer, choices: () => Record<string, [string, Record<string, unknown>]>) {
  const boxes = [...document.querySelectorAll<HTMLInputElement>('[data-cloud]')];
  let handle: DisplayHandle | undefined;
  let shown: string | undefined;
  const show = () => {
    // A hidden page drops the depth stream, the largest one with the colour image.
    const on = document.hidden ? undefined : boxes.find((box) => box.checked && !absent(box));
    const choice = on && choices()[on.dataset.cloud!]!;
    const next = choice && `${on!.dataset.cloud} ${choice[0]}`;
    if (next !== shown) {
      handle?.remove();
      handle = choice && viewer.addDisplay(...choice);
      shown = next;
    }
  };
  document.addEventListener('stack', show);
  document.addEventListener('visibilitychange', show);
  for (const box of boxes) {
    box.disabled = false;
    box.addEventListener('change', () => {
      if (box.checked) for (const other of boxes) other.checked = other === box;
      show();
    });
  }
  show();
}

/** Carries the colour images to the viewer's Worker. Named per tab: the channel reaches every tab of the page. */
const colorChannel = `kiwi-color-${Math.random()}`;
const colorFrames = new BroadcastChannel(colorChannel);

/** Set when no robot answers, and the page runs its own. */
let sim: Awaited<ReturnType<typeof startSim>> | undefined;

/** What the robot's running stack offers. */
let stackHas = new Set<string>();

/** Orbit view from behind and above the robot, looking where it faces. */
const CHASE = { mode: 'orbit', distance: 1.5, pitch: 0.7 } as const;
const TOP = { mode: 'topdown', scale: 160 } as const;

async function startViewer(robot: Robot, fixedFrame: string, onToolEvent: (event: ToolEvent) => void): Promise<CreatedViewer> {
  // What the page showed before it reloaded itself; nothing after a refresh by hand.
  const kept = keptView();
  let following = kept?.following ?? true;
  let topDown = kept?.topDown ?? false;
  $('follow').ariaPressed = String(following);
  $('projection').ariaPressed = String(topDown);
  // Draw on the page, with its own node, where a Worker cannot connect. The simulation's topics live in this page.
  // An https page may be allowed to open ws:// (a browser setting), but that does not reach its Workers.
  const onPage = sim || (location.protocol === 'https:' && url.startsWith('ws:'));
  let source: Parameters<typeof createViewer>[0] = {
    url,
    // The library's worker plus Kiwi's displays.
    worker: () => new Worker(new URL('./viewer-worker.ts', import.meta.url), { type: 'module' }),
  };
  if (onPage) {
    const registry = createDefaultRegistry();
    registerDisplays(registry);
    source = { node: robot.node, registry, mode: 'main' };
  }
  const viewer = await createViewer({
    ...source,
    canvas: $<HTMLCanvasElement>('scene'),
    fixedFrame,
    // Transparent, so the panel colour shows behind the scene.
    background: null,
    nodeName: 'kiwi_console_view',
    // 'rviz' controls: the library's default binds WASD, which drive the robot here.
    // Opens behind a robot that faces along x, so the first TF does not swing the view.
    view: {
      controls: 'rviz', ...CHASE, yaw: Math.PI, follow: following ? { frame: frame('base_footprint') } : null,
      ...(kept && { ...(topDown && TOP), distance: kept.distance, pitch: kept.pitch, scale: kept.scale, yaw: kept.yaw }),
    },
    onToolEvent,
    onError: (error) => console.warn(error),
  });

  toggled(viewer, sceneDisplays(), () => true);
  addLayers(viewer);
  const costmap = document.querySelector<HTMLInputElement>('[data-layer="Costmap"]')!;

  // The library follows position only, so turn the view with the robot here. Follow stays on while the view is
  // moved by hand: the view then glides back to the robot, and keeps the zoom and angle that were chosen.
  /** The robot's heading, as last read from TF. */
  let heading: number | undefined;
  /** The first heading is taken at once: there is no view yet to move smoothly from. */
  let aimed = false;
  let looking = false;
  /** The user's angle, on top of the view from behind (or, from the top, of heading up). */
  let turned = 0;
  /** The kept view, until the robot's place is known and the view is set around it. */
  let restoring = kept;
  /** The robot's place, as last read from TF. */
  let last: Pose | undefined;
  /** A hand is on the view, or it is on its way back: leave the angle alone. */
  let busy = false;
  let rest = 0;
  let glide = 0;
  /** The view's yaw when the hand took it, until that change is counted. */
  let before: number | undefined;
  const behind = () => (topDown ? 0 : Math.PI);
  async function pose() {
    const { translation, rotation: { x, y, z, w } } = await viewer.lookupTransform(fixedFrame, frame('base_footprint'));
    return { ...translation, heading: Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) };
  }
  // The view already reads TF, so ask it instead of subscribing a second time.
  const read = async () => {
    if (looking) return;
    looking = true;
    try {
      last = await pose();
      heading = last.heading;
      if (restoring) {
        const { yaw, target } = toRobot(restoring, last);
        if (following) turned = yaw - last.heading - behind();
        viewer.setView(following ? { yaw } : { yaw, target });
        restoring = undefined;
      }
    } catch {
      // TF has not reported the frames yet.
    } finally {
      looking = false;
    }
  };
  // Ease the angle there every frame: setting it outright jumps, most of all after the view was held for a hand.
  let then = performance.now();
  const turn = (now: number) => {
    const elapsed = now - then;
    then = now;
    requestAnimationFrame(turn);
    if (!following || busy || heading === undefined) return;
    const { yaw } = viewer.getView();
    const off = heading + behind() + turned - yaw;
    const short = Math.atan2(Math.sin(off), Math.cos(off));
    if (Math.abs(short) > 0.002) viewer.setView({ yaw: yaw + short * (aimed ? 1 - Math.exp(-elapsed / 300) : 1) });
    aimed = true;
  };
  requestAnimationFrame(turn);
  onKeepView(() => (restoring || !last ? undefined : fromRobot(viewer.getView(), last, topDown, following)));
  async function recenter() {
    const run = ++glide;
    try {
      const view = viewer.getView();
      if (before !== undefined) turned += view.yaw - before;
      before = undefined;
      // A pan drops the library's follow: ease the focal point back onto the robot, then follow again.
      if (!view.follow) {
        const from = view.target;
        const start = performance.now();
        for (let done = 0; done < 1; ) {
          await new Promise(requestAnimationFrame);
          const to = await pose();
          if (run !== glide || !following) return;
          done = Math.min(1, (performance.now() - start) / 600);
          const k = done * done * (3 - 2 * done);
          viewer.setView({ target: { x: from.x + (to.x - from.x) * k, y: from.y + (to.y - from.y) * k, z: from.z + (to.z - from.z) * k } });
        }
        viewer.setView({ follow: { frame: frame('base_footprint') } });
      }
    } catch {
      // TF has not reported the frames yet.
    }
    if (run === glide) busy = false;
  }
  /** Waits for the hand to rest, so a few moves in a row do not fight the glide. */
  const hold = () => {
    before ??= viewer.getView().yaw;
    glide++;
    busy = true;
    clearTimeout(rest);
  };
  const release = () => {
    clearTimeout(rest);
    if (following) rest = window.setTimeout(() => void recenter(), 1500);
    else {
      busy = false;
      before = undefined;
    }
  };
  const scene = $('scene');
  let pressed = false;
  scene.addEventListener('pointerdown', () => {
    pressed = true;
    hold();
  });
  for (const type of ['pointerup', 'pointercancel']) {
    addEventListener(type, () => {
      if (!pressed) return;
      pressed = false;
      release();
    });
  }
  scene.addEventListener('wheel', () => {
    hold();
    if (!pressed) release();
  }, { passive: true });

  // Ticked on entering Navigate and unticked on entering Teleop; in between, the box is the user's.
  let wasAuto = false;
  setInterval(() => {
    const auto = robot.telemetry.toggles.twist_switch === true;
    if (auto !== wasAuto) {
      wasAuto = costmap.checked = auto;
      costmap.dispatchEvent(new Event('change'));
    }
    void read();
  }, 50);

  $('follow').addEventListener('click', () => {
    following = !following;
    $('follow').ariaPressed = String(following);
    hold();
    before = undefined;
    if (following) return void recenter();
    busy = false;
    viewer.setView({ follow: null });
  });
  $('projection').addEventListener('click', () => {
    topDown = !topDown;
    $('projection').ariaPressed = String(topDown);
    hold();
    busy = false;
    before = undefined;
    turned = 0;
    viewer.setView({ ...(topDown ? TOP : CHASE), ...(following && { follow: { frame: frame('base_footprint') } }) });
  });
  return viewer;
}

/** Teleop and the safety controls. Runs as soon as the robot session is open. */
function startControls(robot: Robot) {
  const { toggles } = robot.telemetry;
  startStackButton(robot);

  /** Ends every autonomous motion and hands the wheels back to the operator. */
  async function stopAll() {
    await attempt('Stop', async () => {
      await robot.cancel();
      if (toggles.waypoint_follow) await robot.setBool('waypoint_follow', false);
      await robot.setBool('twist_switch', false);
    });
  }
  async function setEstop(on: boolean) {
    await attempt('E-stop', () => robot.setBool('emergency_stop', on));
    if (on) await robot.cancel().catch(() => undefined);
  }

  /** Teleop also ends every goal, so none resumes on the next switch to Navigate. */
  function setAuto(auto: boolean) {
    void (auto ? attempt('Mode', () => robot.setBool('twist_switch', true)) : stopAll());
  }
  /** Sends the target that the sticks placed (Navigate only). */
  function sendTarget() {
    void attempt('Target', async () => {
      if (toggles.emergency_stop) throw new Error('release the e-stop first');
      if (!toggles.twist_switch) throw new Error('switch to Navigate first');
      log((await robot.setBool('nav2_send_goal', true)) || 'Target sent to Nav2');
    });
  }
  $('send').addEventListener('click', sendTarget);

  // One press engages, the next releases. On touch-down, so a stop does not wait for the finger to lift.
  const estop = $('estop');
  const press = () => void setEstop(toggles.emergency_stop !== true);
  estop.addEventListener('pointerdown', press);
  estop.addEventListener('keydown', (e) => e.key === 'Enter' && !e.repeat && press());

  for (const button of $('mode').querySelectorAll('button')) {
    button.addEventListener('click', () => setAuto(button.dataset.mode === 'auto'));
  }

  // Each key does what its Steam Deck button does, through the same robot services, so both share one state:
  // a stop engaged by one is released by the other.
  const click = (id: string) => () => void (absent($(id)) || $(id).click());
  const presses: Partial<Record<Action, () => void>> = {
    stop: () => void stopAll(),
    // Releases only a stop that the robot reports; an unknown state engages.
    estop: () => void setEstop(robot.telemetry.toggles.emergency_stop !== true),
    mode: () => void (absent($('mode')) || setAuto(!toggles.twist_switch)),
    send: click('send'),
    record: click('record'),
    patrol: click('patrol'),
    saveMap: click('saveMap'),
    // The other one of Map and Localize.
    localize: () => void (absent($('mapMode')) || $('mapMode').querySelector<HTMLButtonElement>('[aria-pressed="false"]')!.click()),
    clear: click('clear'),
    follow: click('follow'),
  };
  const input = createInput((action) => presses[action]?.(), settings.keys, settings.open);

  const gate = new CommandGate();
  const joyGate = new JoyGate();
  let collisionOff = false;
  setInterval(() => {
    const live = !document.hidden && document.hasFocus();
    const pad = live ? (navigator.getGamepads().find((p) => p?.mapping === 'standard') ?? undefined) : undefined;
    const service = robot.serviceJoy;
    let message = joyGate.next(service, pad);
    // R1 from the keyboard: collision_toggle_node only listens to /joy. Not beside a service, whose own
    // messages would switch it back at once.
    const held = input.held().has('collision');
    if (held && service && !collisionOff) log('Use R1 on the Deck: its joystick service is sending', true);
    const off = held && !service;
    if (off || collisionOff) {
      message ??= { axes: [0, 0, 0, 0], buttons: new Array<number>(12).fill(0) };
      if (off) message = { axes: message.axes, buttons: message.buttons.map((b, i) => (i === 10 ? 1 : b)) };
    }
    collisionOff = off;
    if (message && robot.session.isOpen) robot.sendJoy(message);
  }, 50);
  setInterval(() => {
    const axes = input.read();
    const moving = axes !== null && !toggles.emergency_stop && robot.session.isOpen;
    // Hand driving ends the page's own goal. In Navigate the same input moves the robot's target instead.
    if (moving && !toggles.twist_switch && robot.hasGoal) void robot.cancel();
    const command = gate.next(moving ? toTwist(axes) : null);
    if (command) robot.drive(command);
  }, 50);
}

/** Goals, initial pose, waypoints and map saving. Returns the handler for the viewer's tool events. */
function startNavigation(robot: Robot, viewer: () => CreatedViewer | undefined) {
  const { toggles } = robot.telemetry;
  let armed: 'goal' | 'pose' | undefined;

  function arm(next: typeof armed) {
    const view = viewer();
    if (!view) return log('The 3D view is not ready', true);
    armed = next;
    $('goal').ariaPressed = String(next === 'goal');
    $('pose').ariaPressed = String(next === 'pose');
    $('hint').hidden = !next;
    $('hint').textContent = `Press on the map and drag to set the ${next === 'goal' ? 'goal pose' : 'initial pose'}`;
    // Goals go through the action client (publish: false); the pose tool publishes /initialpose itself.
    view.setTool(next === 'goal' ? { type: 'goal-pose', publish: false } : next === 'pose' ? { type: 'pose-estimate', stamp: 'zero', topic: topic('/initialpose') } : null);
  }

  /** Gives Nav2 the wheels. Refused under e-stop, so no goal waits to start on release. */
  async function toAuto() {
    if (toggles.emergency_stop) throw new Error('release the e-stop first');
    await robot.setBool('twist_switch', true);
  }
  const finished = (what: string) => (status: number) =>
    log(`${what} ${status === 4 ? (what === 'Goal' ? 'reached' : 'complete') : status === 5 ? 'cancelled' : 'failed'}`, status === 6);

  $('goal').addEventListener('click', () => arm(armed === 'goal' ? undefined : 'goal'));
  $('pose').addEventListener('click', () => arm(armed === 'pose' ? undefined : 'pose'));
  $('cancel').addEventListener('click', () => {
    arm(undefined);
    void attempt('Cancel', async () => {
      await robot.cancel();
      if (toggles.waypoint_follow) await robot.setBool('waypoint_follow', false);
    });
  });

  const call = (what: string, service: string, done: string) =>
    void attempt(what, async () => log((await robot.setBool(service, true)) || done));
  $('record').addEventListener('click', () => call('Record', 'record_waypoint', 'Waypoint recorded'));
  $('clear').addEventListener('click', () => confirm('Delete all recorded waypoints?') && call('Clear', 'reset_waypoints', 'Waypoints deleted'));
  // Both answer once the files are on disk; the status line says what happened.
  $('saveMap').addEventListener('click', () => void attempt('Save map', async () => {
    log('Saving the map');
    log(await robot.setBool('save_map', true, 60_000));
  }));
  // Only a localiser asks for a pose estimate, so that control's presence says which mode runs.
  const localizing = () => offered.has('pose');
  const clearMap = $<HTMLButtonElement>('clearMap');
  const mapModes = $('mapMode').querySelectorAll('button');
  let switching = false;
  function showMapMode() {
    const on = localizing();
    // The Map card's label reads this.
    $('mapMode').dataset.mode = switching ? 'switching' : on ? 'localization' : 'mapping';
    for (const button of mapModes) {
      button.ariaPressed = String(!absent(button) && (button.dataset.map === 'localization') === on);
      button.disabled = switching;
    }
    // slam_toolbox cannot save while it localizes.
    $<HTMLButtonElement>('saveMap').disabled = on;
    clearMap.textContent = on ? 'Reload map' : 'Clear map';
  }
  document.addEventListener('stack', showMapMode);
  clearMap.addEventListener('click', () => void attempt('Map', async () => {
    // Reloading loses nothing that was saved; clearing loses the mapping since the last save.
    if (!localizing() && !confirm('Clear the map? Mapping since the last save is lost.')) return;
    clearMap.disabled = true;
    log(localizing() ? 'Reloading the map' : 'Clearing the map');
    try {
      log(await robot.trigger('clear_map', 150_000));
    } finally {
      clearMap.disabled = false;
    }
  }));
  for (const button of mapModes) {
    button.addEventListener('click', () => {
      const wanted = button.dataset.map === 'localization';
      if (switching || wanted === localizing()) return;
      void attempt('Switch', async () => {
        switching = true;
        showMapMode();
        log(wanted ? 'Switching to Localization' : 'Switching to Mapping');
        try {
          // The robot saves the map and starts another slam_toolbox, which takes tens of seconds.
          log(await robot.setBool('localization', wanted, 150_000));
        } finally {
          switching = false;
          showMapMode();
        }
      });
    });
  }
  $('patrol').addEventListener('click', () => void attempt('Waypoints', async () => {
    const start = !toggles.waypoint_follow;
    if (start) await toAuto();
    log((await robot.setBool('waypoint_follow', start)) || (start ? 'Following waypoints' : 'Waypoint following stopped'));
  }));

  return (event: ToolEvent) => {
    if (event.tool === 'goal-pose') {
      arm(undefined);
      void attempt('Goal', async () => {
        await toAuto();
        await robot.goTo(event, finished('Goal'));
        log('Driving to the goal');
      });
    } else if (event.tool === 'pose-estimate') {
      arm(undefined);
      log('Initial pose sent');
    }
  };
}

/** Reloads into the robot as soon as its router answers. */
function awaitRobot() {
  setTimeout(() => {
    Session.open(url, { connectTimeoutMs: 5000 }).then((session) => {
      session.close();
      keepView();
      location.reload();
    }, awaitRobot);
  }, 5000);
}

/** The simulated robot. The library has no service or action server, so the page asks it directly. */
async function simulate(): Promise<Robot> {
  const simulated = (sim = await startSim(teleopTopic(), (message) => log(`Simulation: ${message}`, true)));
  const robot = await connect(simulated.transport, teleopTopic, joyTopic, () => undefined);
  robot.telemetry.toggles = simulated.toggles;
  robot.setBool = async (service, data) => simulated.setBool(service, data);
  robot.trigger = async () => simulated.clearMap();
  robot.goTo = async (pose, done) => simulated.goTo(pose, done);
  robot.cancel = async () => simulated.cancel();
  Object.defineProperty(robot, 'hasGoal', { get: () => simulated.navigating });
  return robot;
}

/** With several robots in the graph, the header asks which one to drive. */
function showRobots(robots: string[]) {
  const list = $<HTMLSelectElement>('robots');
  list.hidden = robots.length < 2;
  const names = robots.includes(namespace()) ? robots : ['', ...robots];
  list.replaceChildren(...names.map((name) => new Option(name || 'robot?', name, false, name === namespace())));
}
$<HTMLSelectElement>('robots').addEventListener('change', (event) => {
  localStorage.setItem('ns', (event.target as HTMLSelectElement).value);
  keepView();
  location.assign(location.pathname);
});

$('alertClose').addEventListener('click', () => ($('alert').hidden = true));

async function start() {
  let robot: Robot;
  // Disconnected by hand: simulate, and leave the robot alone.
  const offline = !!sessionStorage.getItem('offline');
  // No connection is tried, or it failed: the button must not say that one is under way.
  const unlinked = () => { $('connect').dataset.link = 'off'; $('connect').textContent = 'Connect'; };
  try {
    if (offline) { unlinked(); robot = await simulate(); }
    else {
      try {
        robot = await connect(url, teleopTopic, joyTopic, () => undefined);
      } catch (error) {
        const reason = error instanceof Error ? error.message : String(error);
        log(`Cannot connect to Kiwi at ${url}: ${reason}`, true);
        // Only for an address the user gave: a first visit to the published page is there for the simulation.
        if (query.has('router') || localStorage.getItem('router')) {
          notify(connectFailure(url, location.protocol === 'https:', reason));
        }
        unlinked();
        robot = await simulate();
        awaitRobot();
      }
    }
  } catch (error) {
    unlinked();
    log(`Cannot start the simulation: ${error instanceof Error ? error.message : error}`, true);
    return;
  }
  showTelemetry(robot);
  setInterval(() => showTelemetry(robot), 200);
  startControls(robot);

  const odometry = () => robot.watchOdometry(!document.hidden);
  document.addEventListener('visibilitychange', odometry);
  odometry();

  // The Image box and RGBD share one subscription. A hidden page, or neither in use, drops it.
  const pip = $<HTMLDetailsElement>('pip');
  const camera = $<HTMLCanvasElement>('camera');
  const rgbdBox = document.querySelector<HTMLInputElement>('[data-cloud="rgbd"]')!;
  const picture = camera.getContext('bitmaprenderer')!;
  let watching = false;
  let drawing = false;
  const capture = startCapture(camera, download, () => showImage());
  const showImage = () => {
    // A recording goes on with the card minimized, and with the page hidden.
    const boxed = () => (pip.open || capture.recording) && !absent(camera);
    // The robot's compressed cloud carries its own colours.
    const rgbd = () => rgbdBox.checked && !absent(rgbdBox) && !stackHas.has('cloud');
    const on = capture.recording || (!document.hidden && (boxed() || rgbd()));
    if (on === watching) return;
    watching = on;
    robot.watchColor(on ? (jpeg, message) => {
      if (rgbd()) colorFrames.postMessage(message);
      if (!boxed() || drawing) return;
      drawing = true;
      void createImageBitmap(new Blob([jpeg], { type: 'image/jpeg' })).then((bitmap) => {
        // Setting a size clears the canvas, so only when it changes.
        if (picture.canvas.width !== bitmap.width) picture.canvas.width = bitmap.width;
        if (picture.canvas.height !== bitmap.height) picture.canvas.height = bitmap.height;
        picture.transferFromImageBitmap(bitmap);
        capture.ready();
      }).finally(() => (drawing = false));
    } : undefined);
  };
  pip.addEventListener('toggle', showImage);
  // On the document, so it runs after a box has unchecked the others.
  for (const type of ['change', 'stack', 'visibilitychange']) document.addEventListener(type, showImage);
  showImage();
  let viewer: CreatedViewer | undefined;
  const onToolEvent = startNavigation(robot, () => viewer);
  // The page shows what the robot is running, and follows it when the robot restarts with another stack.
  let fixedFrame: string | undefined;
  let waiting = 0;
  await new Promise<void>((ready) => {
    void robot.watchStack((has, odometry, robots) => {
      showRobots(robots);
      // The page asks the simulation directly, so no service or action shows these. Its map is its own frame.
      if (sim) for (const feature of ['estop', 'waypoints', 'send', 'nav', 'savemap', 'localize', 'clearmap']) has.add(feature);
      stackHas = has;
      offered = has;
      grey();
      document.dispatchEvent(new Event('stack'));
      // Without a mapper or localiser there is no map frame. The viewer takes its frame only once, so a change reloads.
      // A stack that can switch keeps the map frame while /map is away for the switch.
      const wanted = frame(has.has('map') || has.has('localize') ? 'map' : 'odom');
      if (fixedFrame && odometry && wanted !== fixedFrame) {
        keepView();
        location.reload();
      }
      // A busy robot reports its map late: wait for it before settling on odom.
      const settle = () => {
        fixedFrame ??= wanted;
        ready();
      };
      clearTimeout(waiting);
      if (wanted === frame('map') || sim) settle();
      else waiting = window.setTimeout(settle, 8000);
    });
  });
  await attempt('3D view', async () => (view3d = viewer = await startViewer(robot, fixedFrame!, onToolEvent)));
  // The Map card takes the robot's place from the 3D view's TF.
  void attempt('Map card', async () => startMapCard(robot.node, async () => {
    const { translation: { x, y }, rotation: q } = await viewer!.lookupTransform(frame('map'), frame('base_footprint'));
    return { x, y, heading: Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)) };
  }, () => ($('mapMode').dataset.mode ?? 'mapping') as 'mapping' | 'localization' | 'switching'));
  // The depth layer needs the camera's intrinsics, so it appears when the camera reports them.
  const intrinsics = await robot.depthCamera;
  if (viewer) {
    // The robot aligns depth to the colour camera, so each RGBD point takes its own pixel's colour.
    const depth = { topic: topic(DEPTH_TOPIC), intrinsics, size: 6 };
    const rgb = { colorBy: 'rgb', colorChannel };
    // The robot's compressed cloud where it publishes one; else the page builds it from compressed depth.
    const cloud = { topic: topic(CLOUD_TOPIC), size: 6 };
    addCloud(viewer, () => stackHas.has('cloud')
      ? { depth: ['cloudini-cloud', { ...cloud, ...BY_DISTANCE }], rgbd: ['cloudini-cloud', { ...cloud, colorBy: 'rgb' }] }
      : { depth: ['depth-cloud', { ...depth, ...BY_DISTANCE }], rgbd: ['depth-cloud', { ...depth, ...rgb }] });
  }
}

void start();
