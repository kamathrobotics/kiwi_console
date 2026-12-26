// Kiwi in MuJoCo: the model lekiwi_mujoco builds, with its wheel kinematics and sensors. No DOM.
import type { MainModule } from '@mujoco/mujoco';

// From lekiwi_control/config/control.yaml and lekiwi_mujoco/config/mujoco.yaml.
const WHEEL_RADIUS = 0.051;
const ROBOT_RADIUS = 0.132239;
const WHEEL_OFFSET = Math.PI / 3;
const WHEELS = ['left_wheel_joint', 'back_wheel_joint', 'right_wheel_joint'];
const BASE_LIMITS = [0.2, 0.17, 0.68];
const WHEEL_LIMIT = 4.4332;
const LIDAR = { rays: 360, min: 0.02, max: 12 };
const TOF = { zones: 8, fov: (45 * Math.PI) / 180, max: 4, height: 0.011 };

export interface Command { vx: number; vy: number; wz: number }

/** Wheel speeds (rad/s) for a body velocity, scaled down together so no wheel or axis exceeds its limit. */
export function wheelSpeeds({ vx, vy, wz }: Command): number[] {
  const scale = Math.max(1, ...[vx, vy, wz].map((v, i) => Math.abs(v) / BASE_LIMITS[i]!));
  const rates = WHEELS.map((_, i) => {
    const angle = WHEEL_OFFSET + (i * 2 * Math.PI) / 3;
    return (Math.sin(angle) * vx - Math.cos(angle) * vy - ROBOT_RADIUS * wz) / WHEEL_RADIUS / scale;
  });
  const over = Math.max(1, ...rates.map((r) => Math.abs(r) / WHEEL_LIMIT));
  return rates.map((r) => r / over);
}

export function createPhysics(mujoco: MainModule, xml: string, meshes: Record<string, Uint8Array>) {
  const vfs = new mujoco.MjVFS();
  for (const [name, bytes] of Object.entries(meshes)) vfs.addBuffer(name, bytes);
  // The model's sensors would cast 360 rays on each 2 ms step: the rays are cast here, at the sensors' rates.
  const model = mujoco.MjModel.from_xml_string(xml.replace(/<sensor>[\s\S]*<\/sensor>/, ''), vfs);
  const data = new mujoco.MjData(model);
  const id = (kind: 'mjOBJ_BODY' | 'mjOBJ_JOINT' | 'mjOBJ_SITE' | 'mjOBJ_CAMERA' | 'mjOBJ_ACTUATOR', name: string) => {
    const found = mujoco.mj_name2id(model, mujoco.mjtObj[kind].value, name);
    if (found < 0) throw new Error(`the model has no ${name}`);
    return found;
  };
  const base = id('mjOBJ_BODY', 'base_link');
  const motors = WHEELS.map((name) => id('mjOBJ_ACTUATOR', name));
  const joints = WHEELS.map((name) => model.jnt_qposadr[id('mjOBJ_JOINT', name)] as number);
  const lidar = Array.from({ length: LIDAR.rays }, (_, i) => id('mjOBJ_SITE', `lidar-${i}`));
  const tofSite = id('mjOBJ_SITE', 'tof_site');
  // The arena's loose props have their own free joints, ahead of the robot's.
  const dof = model.body_dofadr[base] as number;
  mujoco.mj_forward(model, data);

  const vector = (array: ArrayLike<number>, at: number) => [array[3 * at]!, array[3 * at + 1]!, array[3 * at + 2]!];
  // Only group 0, the scene's solid geoms: not the robot's meshes, nor the scene's painted marks.
  const SOLID = [1, 0, 0, 0, 0, 0];
  const range = (from: number[], to: number[]) => mujoco.mj_ray(model, data, from, to, SOLID, true, base, null, null);

  return {
    mujoco,
    model,
    data,
    base,
    camera: id('mjOBJ_CAMERA', 'gemini2_rgb'),
    /** Advances the simulation with the wheels held at the command. */
    step(seconds: number, command: Command) {
      const speeds = wheelSpeeds(command);
      motors.forEach((motor, i) => (data.ctrl[motor] = speeds[i]!));
      for (let n = Math.round(seconds / model.opt.timestep); n > 0; n--) mujoco.mj_step(model, data);
    },
    /** The footprint's pose on the floor, its body velocity, and the wheel angles. */
    state() {
      const m = data.xmat;
      const yaw = Math.atan2(m[9 * base + 3]!, m[9 * base]!);
      const [x, y] = vector(data.xpos, base);
      const [cos, sin] = [Math.cos(yaw), Math.sin(yaw)];
      const vx = data.qvel[dof]!;
      const vy = data.qvel[dof + 1]!;
      return {
        x: x!,
        y: y!,
        yaw,
        velocity: { x: cos * vx + sin * vy, y: -sin * vx + cos * vy, wz: data.qvel[dof + 5]! },
        wheels: joints.map((at) => data.qpos[at]!),
      };
    },
    /** LaserScan ranges, one per degree from the front, anticlockwise. */
    scan(): Float32Array {
      return Float32Array.from(lidar, (site) => {
        const axis = [data.site_xmat[9 * site + 2]!, data.site_xmat[9 * site + 5]!, data.site_xmat[9 * site + 8]!];
        const d = range(vector(data.site_xpos, site), axis);
        return d < LIDAR.min || d > LIDAR.max ? Infinity : d;
      });
    },
    /** One point per zone that sees something, in `tof_frame` (z forward). */
    tof(): Float32Array {
      const r = data.site_xmat.slice(9 * tofSite, 9 * tofSite + 9);
      const turn = ([x, y, z]: number[]) => [0, 1, 2].map((i) => r[3 * i]! * x! + r[3 * i + 1]! * y! + r[3 * i + 2]! * z!);
      const origin = vector(data.site_xpos, tofSite).map((v, i) => v + turn([0, 0, TOF.height])[i]!);
      const points: number[] = [];
      const angle = (i: number) => ((i + 0.5) / TOF.zones - 0.5) * TOF.fov;
      for (let row = 0; row < TOF.zones; row++) {
        for (let column = 0; column < TOF.zones; column++) {
          const ray = [Math.tan(angle(column)), Math.tan(angle(row)), 1];
          const length = Math.hypot(...ray);
          const unit = ray.map((v) => v / length);
          const d = range(origin, turn(unit));
          if (d >= 0 && d <= TOF.max) points.push(unit[0]! * d, unit[1]! * d, unit[2]! * d + TOF.height);
        }
      }
      return Float32Array.from(points);
    },
  };
}
