"""Drive this robot through goals with Nav2 at the formation's leader speed, stopping at each one:

  ros2 run turtlebot3_formation lead 2.80,1.65,90 2.75,2.70,90 --pause 5     x,y,degrees in the map frame
"""
import argparse
import math
import time
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory as share
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('goals', nargs='+', type=lambda s: tuple(map(float, s.split(','))))
    parser.add_argument('--pause', type=float, default=5.0, help='seconds at each goal')
    args = parser.parse_args()
    config = yaml.safe_load((Path(share('turtlebot3_formation')) / 'config/formation.yaml').read_text())
    speed = config['/**']['ros__parameters']['leader_speed']
    rclpy.init()
    node = rclpy.create_node('formation_lead')
    limit = node.create_publisher(SpeedLimit, '/speed_limit', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    handle = None

    def wait(future):
        rclpy.spin_until_future_complete(node, future)
        return future.result()

    try:
        if not client.wait_for_server(timeout_sec=10.0):
            raise SystemExit('Nav2 does not answer')
        for x, y, degrees in args.goals:
            limit.publish(SpeedLimit(percentage=False, speed_limit=speed))
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
            half = math.radians(degrees) / 2
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(half), math.cos(half)
            handle = wait(client.send_goal_async(goal))
            if not handle.accepted:
                raise SystemExit(f'goal {x}, {y} rejected')
            status = wait(handle.get_result_async()).status
            handle = None
            print(f'{x}, {y}: {"arrived" if status == 4 else f"failed ({status})"}', flush=True)
            if status != 4:
                raise SystemExit(1)
            time.sleep(args.pause)
    except KeyboardInterrupt:
        if handle:
            wait(handle.cancel_goal_async())
    finally:
        limit.publish(SpeedLimit(percentage=False, speed_limit=0.0))  # 0 = no limit
        time.sleep(0.2)


if __name__ == '__main__':
    main()
