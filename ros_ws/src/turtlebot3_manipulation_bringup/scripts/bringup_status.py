#!/usr/bin/env python3
"""Bringup check, started by robot.launch.py: one OK/FAIL line per part, then BRINGUP READY or a list of what failed.

    ros2 run turtlebot3_manipulation_bringup bringup_status.py --ros-args -p mode:=hardware -p nav2:=true
"""
import time

import rclpy
from controller_manager_msgs.srv import ListControllers
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, Imu, JointState, LaserScan
from std_srvs.srv import Trigger

GREEN, YELLOW, RED, BOLD, RESET = '\033[32m', '\033[33m', '\033[31m', '\033[1m', '\033[0m'
RATE_S = 2.0  # s a topic is counted for its rate


class Status:
    def __init__(self):
        self.node = rclpy.create_node('bringup_status')
        p = self.node.declare_parameter
        self.mode = p('mode', 'hardware').value
        self.nav2 = p('nav2', True).value
        self.controllers = p('controllers', ['joint_state_broadcaster', 'diff_drive_controller']).value
        self.wait = p('timeout', 60.0).value  # s, for each step
        self.failed = []

    def line(self, ok, what, detail):
        print(f'[bringup] {GREEN + "OK  " if ok else RED + "FAIL"}{RESET} {what}  {detail}', flush=True)
        if not ok:
            self.failed.append(what)

    def ask(self, srv_type, service, good):
        """Call the service until good(response); the last response, or None without any."""
        client, response, end = self.node.create_client(srv_type, service), None, time.monotonic() + self.wait
        while time.monotonic() < end:
            if client.wait_for_service(timeout_sec=1.0):
                future = client.call_async(srv_type.Request())
                rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
                response = future.result() or response
                if response and good(response):
                    break
                time.sleep(1.0)
        return response

    def check_controllers(self):
        def missing(response):
            active = {c.name for c in response.controller if c.state == 'active'} if response else set()
            return [c for c in self.controllers if c not in active]

        off = missing(self.ask(ListControllers, '/controller_manager/list_controllers', lambda r: not missing(r)))
        self.line(not off, 'controllers', f'not active: {", ".join(off)}' if off else f'{len(self.controllers)} active')

    def check_topics(self):
        checks = [('wheels', JointState, '/joint_states'), ('odometry', Odometry, '/odom')]
        if self.mode == 'hardware':
            checks += [('IMU', Imu, '/imu'), ('LiDAR', LaserScan, '/scan'), ('battery', BatteryState, '/battery_state')]
        got = {topic: [] for _, _, topic in checks}
        for _, msg_type, topic in checks:
            self.node.create_subscription(msg_type, topic, got[topic].append, qos_profile_sensor_data)
        end = time.monotonic() + self.wait
        while not all(got.values()) and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        before, end = {t: len(m) for t, m in got.items()}, time.monotonic() + RATE_S
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        for what, _, topic in checks:
            messages = got[topic]
            if not messages:
                self.line(False, what, f'nothing on {topic} after {self.wait:.0f} s')
            elif what == 'battery':
                b = messages[-1]
                self.line(b.voltage > 7.0, what, f'{b.voltage:.2f} V, {100 * b.percentage:.0f} %')  # below: no battery
            else:
                hz = (len(messages) - before[topic]) / RATE_S
                self.line(hz > 0, what, f'{topic} {hz:.0f} Hz')

    def run(self):
        print(f'[bringup] checking ({self.mode})', flush=True)
        self.check_controllers()
        self.check_topics()
        if self.nav2:
            r = self.ask(Trigger, '/lifecycle_manager_nav2/is_active', lambda r: r.success)
            self.line(bool(r and r.success), 'Nav2', 'active' if r and r.success else f'not active after {self.wait:.0f} s')
        end = f'{YELLOW}{BOLD}==== PROBLEMS: {", ".join(self.failed)}' if self.failed else f'{GREEN}{BOLD}==== BRINGUP READY'
        print(f'[bringup] {end} ===={RESET}', flush=True)


def main():
    rclpy.init()
    try:
        Status().run()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
