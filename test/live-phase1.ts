// Live check against the robot: node test/live-phase1.ts ws://kiwi:7582
import { connect } from '../src/robot.ts';

const robot = await connect(process.argv[2] ?? 'ws://kiwi:7582', () => '/kiwi_console/test_cmd', () => '/kiwi_console/joy_test', () => undefined);
await new Promise((r) => setTimeout(r, 6000));
console.log(JSON.stringify(robot.telemetry));
await robot.node.graph.ready;
console.log('topics on graph:', robot.node.graph.topics().length);
robot.session.close();
process.exit(robot.telemetry.battery && robot.telemetry.velocity !== undefined ? 0 : 1);
