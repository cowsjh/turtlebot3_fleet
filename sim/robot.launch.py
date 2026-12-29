"""ROS side of one sim robot: robot_state_publisher and Nav2 with the real robot's nav2.yaml. sim/run.py plays the hardware."""
from pathlib import Path

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml

SIM = Path(__file__).resolve().parent


def start(context):
    name = LaunchConfiguration('robot').perform(context)
    pose = yaml.safe_load((SIM / 'robots.yaml').read_text())[name]
    model = xacro.process_file(str(Path(share('turtlebot3_manipulation_description'))
                                   / 'urdf/turtlebot3_manipulation.urdf.xacro')).toxml()
    amcl = 'amcl.ros__parameters.'
    params = RewrittenYaml(
        source_file=str(Path(share('turtlebot3_manipulation_bringup')) / 'config/nav2.yaml'),
        param_rewrites={
            **{f'{amcl}initial_pose.{k}': str(float(pose[k])) for k in ('x', 'y', 'yaw')},
            f'{amcl}saved_pose_filepath': str(Path.home() / f'.ros/sim_{name}_amcl_pose.yaml'),
            f'{amcl}initialize_at_saved_pose': 'false',
        }, convert_types=True)
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(model, value_type=str), 'use_sim_time': True}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(share('nav2_bringup')) / 'launch/bringup_launch.py')),
            launch_arguments={
                'map': LaunchConfiguration('map'), 'use_sim_time': 'true', 'params_file': params,
                'use_keepout_zones': 'false', 'use_speed_zones': 'false',
            }.items()),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', description='Robot name in sim/robots.yaml'),
        DeclareLaunchArgument('map', default_value=str(SIM.parent / 'maps/arena_1216_final.yaml')),
        OpaqueFunction(function=start),
    ])
