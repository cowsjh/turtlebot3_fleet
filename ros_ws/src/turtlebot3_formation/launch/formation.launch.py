"""Formation node of this robot. The name comes from robot:= or WAFFLE_NAME, the domain from the shell."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    changes = {'robot': arg('robot'), 'use_sim_time': arg('use_sim_time') == 'true'}
    if arg('order'):
        changes['order'] = arg('order').split(',')
    return [Node(package='turtlebot3_formation', executable='formation', output='screen',
                 parameters=[str(Path(share('turtlebot3_formation')) / 'config/formation.yaml'), changes])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value=os.environ.get('WAFFLE_NAME', '')),
        DeclareLaunchArgument('order', default_value='', description='e.g. waffle3,waffle2,waffle1 (leader first)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=start),
    ])
