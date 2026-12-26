#!/usr/bin/env python3
"""Run on kiwi: start and stop the robot stack for Kiwi Console.

/kiwi_stack/run (SetBool) starts or stops the bringup. /kiwi_stack/state (String, JSON, 1 Hz) says
what it does and what the battery holds, also while the stack is off. A stop engages the e-stop,
then interrupts the launch, so that the motor driver stops the wheels and removes torque.
"""

import json
import os
import signal
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool

LAUNCH = os.environ.get(
    'KIWI_STACK_CMD',
    'source ~/ros2_ws/install/local_setup.bash; exec ros2 launch lekiwi_bringup lekiwi.launch.py')
BATTERY = os.environ.get('INA260_BATTERY_STATE', '/run/ina260-battery-monitor/state.json')
LOG = os.path.expanduser('~/kiwi_stack_launch.log')
CRITICAL = 0.10


def battery():
    """Return (fraction or None, charging) from the battery service, which needs no ROS."""
    try:
        with open(BATTERY) as stream:
            state = json.load(stream)
        if state['sensor_ok'] and time.time() - state['wall_time'] < 10:
            # sensor_msgs/BatteryState: 1 charging, 4 full.
            return state['percentage'], state['power_supply_status'] in (1, 4)
    except (OSError, ValueError, KeyError):
        pass
    return None, False


class Stack(Node):
    """Own one launch process."""

    def __init__(self):
        super().__init__('kiwi_stack')
        self.child = None
        self.stopping = False
        self.ended = 0.0
        self.message = ''
        self.state = self.create_publisher(String, '/kiwi_stack/state', 1)
        self.estop = self.create_client(SetBool, '/emergency_stop')
        self.create_service(SetBool, '/kiwi_stack/run', self.run)
        self.create_timer(1.0, self.report)

    def phase(self):
        """Return stopped, starting, running, stopping or external (started by someone else)."""
        up = 'controller_manager' in self.get_node_names()
        if self.child and self.child.poll() is None:
            return 'stopping' if self.stopping else 'running' if up else 'starting'
        if self.child:
            if not self.stopping:
                self.message = f'The stack ended (code {self.child.returncode}).'
            self.child, self.ended = None, time.monotonic()
        # The graph forgets the nodes a moment after they exit.
        return 'external' if up and time.monotonic() - self.ended > 5 else 'stopped'

    def report(self):
        level, charging = battery()
        self.state.publish(String(data=json.dumps({
            'state': self.phase(), 'battery': level, 'charging': charging,
            'message': self.message})))

    def run(self, request, response):
        phase = self.phase()
        level, charging = battery()
        if request.data and phase != 'stopped':
            response.message = f'The stack is {phase}.'
        elif request.data and level is not None and level <= CRITICAL and not charging:
            response.message = 'Battery critical. Charge first.'
        elif request.data:
            self.stopping, self.message = False, ''
            with open(LOG, 'w') as log:
                self.child = subprocess.Popen(
                    ['bash', '-c', LAUNCH], stdout=log, stderr=subprocess.STDOUT,
                    start_new_session=True)
            response.success = True
        elif phase in ('starting', 'running'):
            self.stopping = True
            threading.Thread(target=self.stop, args=(self.child,)).start()
            response.success = True
        else:
            response.message = ('Started outside the console. Stop it there.'
                                if phase == 'external' else f'The stack is {phase}.')
        return response

    def stop(self, child):
        """Engage the e-stop, then end the launch, harder each time it does not exit."""
        if self.estop.service_is_ready():
            future = self.estop.call_async(SetBool.Request(data=True))
            deadline = time.monotonic() + 2
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.05)
        for sig, wait in ((signal.SIGINT, 30), (signal.SIGTERM, 10), (signal.SIGKILL, 5)):
            try:
                os.killpg(child.pid, sig)
                child.wait(wait)
                return
            except ProcessLookupError:
                return
            except subprocess.TimeoutExpired:
                self.get_logger().warning(f'The stack did not exit on {sig.name}.')


def main():
    rclpy.init()
    node = Stack()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        # Do not leave a stack that nobody can stop from the page.
        if node.child and node.child.poll() is None:
            os.killpg(node.child.pid, signal.SIGINT)
            node.child.wait(30)


if __name__ == '__main__':
    main()
