"""One node per robot, on its Pi: tells the others where it is, and follows the robot in front.

/fleet/state (nav_msgs/Odometry, pose in the map frame, 10 Hz) is what the robots tell each other. A follower opens a
second participant in the domain of the robot in front to hear it, so following needs no PC. Its speed command goes in
at cmd_vel_nav, where Nav2's own controller does: the velocity smoother and the collision monitor stay in between.
/fleet/follow (std_srvs/SetBool) turns following off and on; while off the node sends no command and Nav2 may drive.
"""
import csv
import math
import os
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.context import Context
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import SetBool
from tf2_msgs.msg import TFMessage
from waffle_identity import DOMAINS

from .control import Trail, compose, follow

NUMBERS = ['target_gap', 'tolerance', 'min_safe_gap', 'front_timeout', 'max_speed', 'gap_gain', 'lookahead']
OWN_TIMEOUT = 0.5  # s without own odom


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Formation(Node):
    def __init__(self):
        super().__init__('formation')
        self.robot = self.declare_parameter('robot', '').value
        order = list(self.declare_parameter('order', ['']).value)
        self.p = {n: float(self.declare_parameter(n, rclpy.Parameter.Type.DOUBLE).value) for n in NUMBERS}
        if self.robot not in order or any(r not in DOMAINS for r in order):
            raise SystemExit(f'robot {self.robot!r} must be in order {order}, names: {list(DOMAINS)}')
        place = order.index(self.robot)
        self.front = order[place - 1] if place else None
        self.map_odom = self.pose = self.trail = self.front_pose = None
        self.speed = self.turn_rate = self.front_speed = 0.0
        self.heard = self.moved = -math.inf  # wall time of the last news: front robot, own odom
        self.on, self.said = True, None
        self.create_subscription(TFMessage, '/tf', self.on_tf, 50)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.state = self.create_publisher(Odometry, '/fleet/state', 10)
        self.create_timer(0.1, self.tell)
        self.get_logger().info(f'{self.robot}: ' + (f'following {self.front}' if self.front else 'leader'))
        if self.front:
            self.command = self.create_publisher(TwistStamped, 'cmd_vel_nav', 10)
            self.create_service(SetBool, '/fleet/follow', self.on_switch)
            # The same step between domains in the sim (83..) as on the real robots (63..)
            domain = int(os.environ.get('ROS_DOMAIN_ID', '0')) + DOMAINS[self.front] - DOMAINS[self.robot]
            self.other = Context()
            self.other.init(domain_id=domain)
            self.ear = rclpy.create_node(f'formation_ear_{self.robot}', context=self.other)
            self.ear.create_subscription(Odometry, '/fleet/state', self.on_front, qos_profile_sensor_data)
            self.ear_executor = SingleThreadedExecutor(context=self.other)
            self.ear_executor.add_node(self.ear)
            folder = Path(os.environ.get('ROS_HOME') or Path.home() / '.ros') / 'formation'
            folder.mkdir(parents=True, exist_ok=True)
            self.file = (folder / time.strftime(f'%Y%m%d-%H%M%S-{self.robot}.csv')).open('w', newline='')
            self.log = csv.writer(self.file)
            self.log.writerow('time front state path_gap_m straight_gap_m front_speed v w'.split())

    def on_tf(self, msg):
        for t in msg.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
                v = t.transform.translation
                self.map_odom = v.x, v.y, yaw_of(t.transform.rotation)

    def on_odom(self, msg):
        if self.map_odom:
            q = msg.pose.pose
            self.pose = compose(self.map_odom, (q.position.x, q.position.y, yaw_of(q.orientation)))
            self.speed, self.turn_rate, self.moved = msg.twist.twist.linear.x, msg.twist.twist.angular.z, time.monotonic()

    def on_front(self, msg):
        q = msg.pose.pose
        self.front_pose, self.front_speed = (q.position.x, q.position.y, yaw_of(q.orientation)), msg.twist.twist.linear.x
        self.heard = time.monotonic()
        if self.trail:
            self.trail.add(self.front_pose)

    def on_switch(self, request, response):
        self.on, self.trail = request.data, None  # a new trail starts from where the robots are then
        if not self.on:
            self.send(0.0, 0.0)
        response.success, response.message = True, f'following {self.front}' if self.on else 'not following'
        return response

    def tell(self):
        if self.pose is None or time.monotonic() - self.moved > OWN_TIMEOUT:
            return  # silence makes the robot behind stop
        msg = Odometry()
        msg.header.stamp, msg.header.frame_id, msg.child_frame_id = self.get_clock().now().to_msg(), 'map', self.robot
        msg.pose.pose.position.x, msg.pose.pose.position.y = self.pose[:2]
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(self.pose[2] / 2), math.cos(self.pose[2] / 2)
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = self.speed, self.turn_rate
        self.state.publish(msg)

    def send(self, v, w):
        msg = TwistStamped()
        msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), 'base_footprint'
        msg.twist.linear.x, msg.twist.angular.z = v, w
        self.command.publish(msg)

    def step(self):
        """One control step of a follower, 20 Hz."""
        if not self.on:
            return
        now, v, w, gap = time.monotonic(), 0.0, 0.0, None
        if self.pose is None or now - self.moved > OWN_TIMEOUT:
            state = 'no own position'
        elif now - self.heard > self.p['front_timeout']:
            state = 'front robot lost'
        else:
            if self.trail is None:
                self.trail = Trail(self.pose, self.front_pose)
            self.trail.advance(self.pose)
            gap = self.trail.length()
            v, w, state = follow(self.pose, self.trail, self.front_speed, self.p)
        self.send(v, w)
        if state != self.said:
            self.get_logger().info(state if gap is None else f'{state}, gap {gap:.2f} m')
            self.said = state
        straight = math.dist(self.pose[:2], self.front_pose[:2]) if gap is not None else None
        self.log.writerow([f'{time.time():.2f}', self.front, state,
                           *('' if n is None else f'{n:.3f}' for n in (gap, straight, self.front_speed, v, w))])


def main():
    rclpy.init()
    node = Formation()
    try:
        if not node.front:
            rclpy.spin(node)
        # Wall clock, not a ROS timer: a stopped /clock must not stop the watch over the link
        following = time.monotonic()
        while rclpy.ok() and node.front:
            rclpy.spin_once(node, timeout_sec=0.01)
            node.ear_executor.spin_once(timeout_sec=0.0)
            if time.monotonic() >= following:
                following = time.monotonic() + 0.05
                node.step()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.front:
            if rclpy.ok():
                node.send(0.0, 0.0)
            node.file.close()


if __name__ == '__main__':
    main()
