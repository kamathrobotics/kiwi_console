// Live check of the Nav2 action client. Safe: it runs only in Manual mode, where the twist switch
// drops everything Nav2 sends. node test/live-nav.ts ws://kiwi:7582
import { connect } from '../src/robot.ts';

const robot = await connect(process.argv[2] ?? 'ws://kiwi:7582', () => '/kiwi_console/test_cmd', () => '/kiwi_console/joy_test', () => undefined);
const wait = (ms: number) => new Promise((r) => setTimeout(r, ms));
await wait(3000);
if (robot.telemetry.toggles.twist_switch !== false) throw new Error('refusing: the robot is not in Manual mode');

let status: number | undefined;
await robot.goTo({ x: 0, y: 0, yaw: 0 }, (s) => (status = s));
console.log('goal accepted');
await wait(500);
await robot.cancel();
await wait(3000);
console.log('final status', status, '(4 succeeded, 5 cancelled)');
console.log('record:', await robot.setBool('record_waypoint', true));
console.log('clear:', await robot.setBool('reset_waypoints', true));
robot.session.close();
process.exit(status === 4 || status === 5 ? 0 : 1);
