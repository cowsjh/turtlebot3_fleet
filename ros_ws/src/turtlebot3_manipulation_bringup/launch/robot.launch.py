"""Start the Waffle MPX controllers and the hardware for the selected backend."""
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from waffle_identity import configure_robot, publisher_name, robot_argument


def camera_options(config_dir, mode, project3, stereo, wrist_near):
    near = wrist_near == 'true'
    if near and (mode != 'hardware' or project3.lower() != 'true' or stereo.lower() != 'false'):
        raise ValueError('wrist_near requires mode:=hardware project3_cameras:=true stereo:=false')
    options = {
        'camera_namespace': '', 'camera_name': 'camera',
        'align_depth.enable': 'true', 'enable_sync': 'true',
        'config_file': str(config_dir / 'd435_stereo.yaml') if stereo.lower() == 'true' else "''",
        'enable_infra1': stereo, 'enable_infra2': stereo,
        'depth_module.infra_profile': '640,480,30',
        'depth_module.depth_profile': '424,240,30' if near else '640,480,30',
        'rgb_camera.color_profile': '1280,720,30' if near else '640,480,30',
    }
    if near:
        preset = config_dir / 'd435_wrist_near.json'
        if not preset.is_file():
            raise FileNotFoundError(f'{preset} is missing. Rebuild turtlebot3_manipulation_bringup.')
        options['json_file_path'] = str(preset)
    return options


def navigation_after(spawner, map_file, robot_name):
    """Start Nav2 once the controllers are active: without odom it gives up after 60 s."""
    path = Path(map_file).expanduser().resolve()
    if not path.is_file():
        raise FileNotFoundError(f'map not found: {path}')
    launch = Path(share('turtlebot3_manipulation_bringup')) / 'launch/navigation.launch.py'
    # forwarding=False keeps the camera launch's arguments out of Nav2.
    nav2 = GroupAction(forwarding=False, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(launch)),
        launch_arguments={'map': str(path), 'robot_name': robot_name}.items())])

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
    has_arm = arg('arm') == 'true'
    if not has_arm and arg('project3_cameras').lower() == 'true':
        raise ValueError('project3_cameras mounts the D435 on the wrist: it requires arm:=true')
    config_dir = Path(share('turtlebot3_manipulation_bringup')) / 'config'
    camera = camera_options(config_dir, mode, arg('project3_cameras'), arg('stereo'), arg('wrist_near'))
    description = Path(share('turtlebot3_manipulation_description'))
    model = xacro.process_file(str(description / 'urdf/turtlebot3_manipulation.urdf.xacro'), mappings={
        'arm': arg('arm'),
        'use_fake_hardware': str(mode == 'mock').lower(),
        'opencr_port': arg('opencr_port'),
        'project3_cameras': arg('project3_cameras'),
        'camera_mount_xyz': arg('camera_mount_xyz'),
        'camera_mount_rpy': arg('camera_mount_rpy'),
    }).toxml()
    config = str(config_dir / 'hardware_controller_manager.yaml')
    controllers = ['joint_state_broadcaster', 'diff_drive_controller']
    if has_arm:
        controllers += ['arm_controller', 'gripper_controller']
    nodes = [
        *setup,
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name=publisher_name(name) if name else None,
             parameters=[{'robot_description': ParameterValue(model, value_type=str)}]),
        Node(package='controller_manager', executable='ros2_control_node', parameters=[config]),
    ]
    if mode == 'hardware':
        controllers.append('imu_broadcaster')
        nodes.extend([
            Node(package='coin_d4_driver', executable='single_coin_d4_node',
                 parameters=[str(Path(share('coin_d4_driver')) / 'params/single_lidar_node.yaml'),
                             {'port': arg('lidar_port'), 'frame_id': 'base_scan'}]),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(
                str(Path(share('realsense2_camera')) / 'launch/rs_launch.py')),
                launch_arguments=camera.items()),
        ])
    spawner = Node(package='controller_manager', executable='spawner',
                   arguments=[*controllers, '--param-file', config, '--activate-as-group', '--switch-timeout', '120',
                                 '--controller-ros-args',
                                 '-r /diff_drive_controller/cmd_vel:=/cmd_vel -r /diff_drive_controller/odom:=/odom -r /imu_broadcaster/imu:=/imu'])
    if arg('map') != 'none':
        nodes.append(navigation_after(spawner, arg('map'), name))
    nodes.append(spawner)
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='hardware', choices=['hardware', 'mock']),
        robot_argument(),
        DeclareLaunchArgument('arm', default_value='false', choices=['true', 'false'],
                              description='true: robot with the OpenManipulator-X'),
        DeclareLaunchArgument('map', default_value='none',
                              description='Map YAML: also start Nav2 with it. none: bringup only.'),
        DeclareLaunchArgument('stereo', default_value='false'),
        DeclareLaunchArgument('opencr_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('project3_cameras', default_value='false'),
        DeclareLaunchArgument('wrist_near', default_value='false', choices=['false', 'true'],
                              description='R6 wrist D435 only. Short-range depth for stationary grasping.'),
        DeclareLaunchArgument('camera_mount_xyz', default_value='0.1061547 0 0.065'),
        DeclareLaunchArgument('camera_mount_rpy', default_value='0 0 0'),
        OpaqueFunction(function=start),
    ])
