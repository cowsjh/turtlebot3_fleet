"""Start the Waffle MPX controllers and the hardware for the selected backend."""
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from waffle_identity import configure_robot, publisher_name, robot_argument


def navigation_after(spawner, map_file, robot_name):
    """Start Nav2 once the controllers are active: without odom it gives up after 60 s."""
    path = Path(map_file).expanduser().resolve()
    if not path.is_file():
        raise FileNotFoundError(f'map not found: {path}')
    launch = Path(share('turtlebot3_manipulation_bringup')) / 'launch/navigation.launch.py'
    nav2 = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch)),
                                    launch_arguments={'map': str(path), 'robot_name': robot_name}.items())

    def on_exit(event, context):
        if event.returncode == 0:
            return [LogInfo(msg=f'Controllers active, starting Nav2 with {path}'), nav2]
        return [LogInfo(msg='Controllers failed to start: Nav2 is not started')]

    return RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=on_exit))


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    mode = arg('mode')
    name, setup = configure_robot(context) if mode == 'hardware' else ('', [])
    config_dir = Path(share('turtlebot3_manipulation_bringup')) / 'config'
    description = Path(share('turtlebot3_manipulation_description'))
    model = xacro.process_file(str(description / 'urdf/turtlebot3_manipulation.urdf.xacro'), mappings={
        'use_fake_hardware': str(mode == 'mock').lower(),
        'opencr_port': arg('opencr_port'),
    }).toxml()
    config = str(config_dir / 'hardware_controller_manager.yaml')
    controllers = ['joint_state_broadcaster', 'diff_drive_controller']
    nodes = [
        *setup,
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name=publisher_name(name) if name else None,
             parameters=[{'robot_description': ParameterValue(model, value_type=str)}]),
        Node(package='controller_manager', executable='ros2_control_node', parameters=[config],
             # it warns once a second while no cmd_vel comes (the robot at rest)
             ros_arguments=['--log-level', 'diff_drive_controller:=error']),
    ]
    if mode == 'hardware':
        controllers += ['imu_broadcaster', 'battery_state_broadcaster']
        nodes.extend([
            Node(package='coin_d4_driver', executable='single_coin_d4_node',
                 parameters=[str(Path(share('coin_d4_driver')) / 'params/single_lidar_node.yaml'),
                             {'port': arg('lidar_port'), 'frame_id': 'base_scan'}]),
        ])
    spawner = Node(package='controller_manager', executable='spawner',
                   arguments=[*controllers, '--param-file', config, '--activate-as-group', '--switch-timeout', '120',
                                 '--controller-ros-args',
                                 '-r /diff_drive_controller/cmd_vel:=/cmd_vel -r /diff_drive_controller/odom:=/odom -r /imu_broadcaster/imu:=/imu '
                                 '-r /battery_state_broadcaster/battery_state:=/battery_state'])
    if arg('map') != 'none':
        nodes.append(navigation_after(spawner, arg('map'), name))
    nodes.append(spawner)
    nodes.append(Node(package='turtlebot3_manipulation_bringup', executable='bringup_status.py', output='screen',
                      parameters=[{'mode': mode, 'nav2': arg('map') != 'none', 'controllers': controllers}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='hardware', choices=['hardware', 'mock']),
        robot_argument(),
        DeclareLaunchArgument('map', default_value='none',
                              description='Map YAML: also start Nav2 with it. none: bringup only.'),
        DeclareLaunchArgument('opencr_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        OpaqueFunction(function=start),
    ])
