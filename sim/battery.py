"""Simulated battery for each sim robot, as /battery_state like the real one: python3 sim/battery.py [--full-to-empty 300]

It drains by itself, faster while driving. To test low battery or charging on one robot (after source sim/env.sh waffle2):
  ros2 topic pub --once /sim/battery_percent std_msgs/msg/Float32 "{data: 25.0}"
  ros2 topic pub --once /sim/charging std_msgs/msg/Bool "{data: true}"
"""
import argparse
import os
import time
from pathlib import Path

import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, Float32

EMPTY, FULL = 11.0, 12.6  # V, 3-cell LiPo


class Battery:
    def __init__(self, name, domain, seconds):
        self.percent, self.charging, self.driving, self.step = 100.0, False, False, 100.0 / seconds
        self.context = Context()
        self.context.init(domain_id=domain)
        self.node = rclpy.create_node('sim_battery', context=self.context)
        self.pub = self.node.create_publisher(BatteryState, '/battery_state', 10)
        self.node.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.node.create_subscription(Float32, '/sim/battery_percent', self.on_percent, 10)
        self.node.create_subscription(Bool, '/sim/charging', self.on_charging, 10)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)

    def on_odom(self, msg):
        self.driving = abs(msg.twist.twist.linear.x) > 0.01 or abs(msg.twist.twist.angular.z) > 0.05

    def on_percent(self, msg):
        self.percent = max(0.0, min(100.0, msg.data))

    def on_charging(self, msg):
        self.charging = msg.data

    def tick(self, dt):
        """Driving empties it in --full-to-empty seconds, standing takes four times as long, charging is twice as fast."""
        rate = 2.0 if self.charging else -1.0 if self.driving else -0.25
        self.percent = max(0.0, min(100.0, self.percent + rate * self.step * dt))
        msg = BatteryState(voltage=EMPTY + (FULL - EMPTY) * self.percent / 100, percentage=self.percent / 100, present=True,
                           power_supply_status=BatteryState.POWER_SUPPLY_STATUS_FULL if self.charging and self.percent >= 100
                           else BatteryState.POWER_SUPPLY_STATUS_CHARGING if self.charging
                           else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
        msg.header.stamp = self.node.get_clock().now().to_msg()
        self.pub.publish(msg)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--full-to-empty', type=float, default=300.0, help='seconds of driving (default 300)')
    args = parser.parse_args()
    for key in ('ROS_LOCALHOST_ONLY', 'ROS_STATIC_PEERS', 'FASTDDS_DEFAULT_PROFILES_FILE'):
        os.environ.pop(key, None)
    os.environ.update(ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    robots = yaml.safe_load(Path(__file__).with_name('robots.yaml').read_text())
    batteries = [Battery(n, r['domain'], args.full_to_empty) for n, r in robots.items()]
    print('simulated battery: ' + ', '.join(robots), flush=True)
    last = time.monotonic()
    try:
        while True:
            end = last + 1.0
            while time.monotonic() < end:
                for b in batteries:
                    b.executor.spin_once(timeout_sec=0.01)
            now = time.monotonic()
            for b in batteries:
                b.tick(now - last)
            last = now
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
