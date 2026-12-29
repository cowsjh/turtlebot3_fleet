"""Isaac Sim 6.2 with N robots of sim/robots.yaml in sim/big_maze.usda. sim/start.sh starts this together with Nav2.

  source sim/env.sh waffle1 && ~/IsaacSim_venv/bin/python sim/run.py --robots 1

Takes the place of the hardware side of robot.launch.py (ros2_control, OpenCR, LiDAR driver). Each robot has its own
ROS domain, as the real ones do, with the same topics: in /cmd_vel; out /odom, /joint_states, /scan, TF odom ->
base_footprint, and /clock. /sim/pose is the true pose in the map frame, to measure errors with. Odometry comes from the wheel joints with the controller's wheel values, so it slips and
drifts as on the robot. Not simulated: firmware, motor delay, /imu, battery.
The robots exist only in the session layer: saving the stage does not put them into the scene file.
"""
import argparse
import math
import time
from pathlib import Path

import yaml

SIM = Path(__file__).resolve().parent
ROBOTS = yaml.safe_load((SIM / 'robots.yaml').read_text())
parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument('--robots', type=int, default=len(ROBOTS), choices=range(1, len(ROBOTS) + 1))
parser.add_argument('--headless', action='store_true', help='no window')
args = parser.parse_args()
NAMES = list(ROBOTS)[:args.robots]
DRIVE = yaml.safe_load((SIM.parent / 'ros_ws/src/turtlebot3_manipulation_bringup/config/hardware_controller_manager.yaml')
                       .read_text())['diff_drive_controller']['ros__parameters']

from isaacsim import SimulationApp  # noqa: E402
app = SimulationApp({'headless': args.headless, 'disable_viewport_updates': args.headless})

import numpy as np  # noqa: E402
import omni.physx  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
import rclpy  # noqa: E402
from builtin_interfaces.msg import Time  # noqa: E402
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from pxr import Gf, Usd, UsdGeom  # noqa: E402
from rclpy.context import Context  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from sensor_msgs.msg import JointState, LaserScan  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

BASE = 'Geometry/base_footprint'  # articulation root
WHEELS = ['wheel_left_joint', 'wheel_right_joint']
RADIUS, SEPARATION = DRIVE['wheel_radius'], DRIVE['wheel_separation']
MAX_V, MAX_W = DRIVE['linear.x.max_velocity'], DRIVE['angular.z.max_velocity']
APP_DT = 0.01   # s, one app update = two physics steps (200 Hz, big_maze.usda)
ODOM_EVERY = 2  # updates: 50 Hz, the controller_manager's update_rate


class Lidar:
    """RTX LiDAR as LaserScan in the layout of coin_d4_driver: 0..2 pi counterclockwise, 0 = no return."""

    def __init__(self, prim):
        from isaacsim.sensors.experimental.rtx import LidarSensor, parse_generic_model_output_data
        self.parse = parse_generic_model_output_data
        core = 'omni:sensor:Core:'
        rate = prim.GetAttribute(core + 'scanRateBaseHz').Get()
        self.bins, self.period = int(prim.GetAttribute(core + 'patternFiringRateHz').Get() // rate), 1.0 / rate
        self.near, self.far = (prim.GetAttribute(core + n).Get() for n in ('nearRangeM', 'farRangeM'))
        self.sensor, self.last = LidarSensor(str(prim.GetPath()), annotators=['generic-model-output']), None

    def read(self, stamp):
        """The new revolution as a message, or None."""
        data, _ = self.sensor.get_data('generic-model-output')
        g = self.parse(data) if data is not None else None
        if g is None or g.numElements == 0 or g.timestampNs == self.last:
            return None
        self.last = g.timestampNs
        step = 2 * math.pi / self.bins
        azimuth = np.radians(np.asarray(g.x, dtype=float)) % (2 * math.pi)
        ranges = np.full(self.bins, np.inf, dtype=np.float32)
        np.minimum.at(ranges, np.round(azimuth / step).astype(int) % self.bins, np.asarray(g.z, dtype=np.float32))
        ranges[~np.isfinite(ranges)] = 0.0
        msg = LaserScan(angle_min=0.0, angle_max=2 * math.pi, angle_increment=step, scan_time=self.period,
                        time_increment=self.period / (self.bins - 1), range_min=float(self.near),
                        range_max=float(self.far), ranges=ranges.tolist())
        msg.header.stamp, msg.header.frame_id = stamp, 'base_scan'
        return msg


class Robot:
    """ROS side of one robot, in a context (= domain) of its own."""

    def __init__(self, name, lidar):
        self.lidar, self.command, self.heard = lidar, (0.0, 0.0), -math.inf
        self.x = self.y = self.yaw = 0.0
        self.angles, self.now = None, 0.0
        self.context = Context()
        self.context.init(domain_id=ROBOTS[name]['domain'])  # no signal handler: Kit owns Ctrl+C
        self.node = rclpy.create_node('isaac_sim', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.clock = self.node.create_publisher(Clock, '/clock', 10)
        self.tf = self.node.create_publisher(TFMessage, '/tf', 100)
        self.odom = self.node.create_publisher(Odometry, '/odom', 10)
        self.joints = self.node.create_publisher(JointState, '/joint_states', 10)
        self.truth = self.node.create_publisher(PoseStamped, '/sim/pose', 10)
        self.scan = self.node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.node.create_subscription(TwistStamped, '/cmd_vel', self.on_command, 10)

    def on_command(self, msg):
        self.command = (max(-MAX_V, min(MAX_V, msg.twist.linear.x)), max(-MAX_W, min(MAX_W, msg.twist.angular.z)))
        self.heard = self.now

    def wheel_speeds(self):
        v, w = self.command if self.now - self.heard <= DRIVE['cmd_vel_timeout'] else (0.0, 0.0)
        side = w * SEPARATION / 2
        return [(v - side) / RADIUS, (v + side) / RADIUS]

    def publish_odom(self, stamp, angles, speeds):
        """angles, speeds: left and right wheel joint, rad and rad/s."""
        if self.angles is not None:
            # PhysX wraps a joint angle at +-2 pi: take the short way round
            left, right = (math.remainder(d, math.tau) * RADIUS for d in angles - self.angles)
            turn = (right - left) / SEPARATION
            self.x += (left + right) / 2 * math.cos(self.yaw + turn / 2)
            self.y += (left + right) / 2 * math.sin(self.yaw + turn / 2)
            self.yaw += turn
        self.angles = angles
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, 'odom', 'base_footprint'
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        odom.pose.covariance[::7] = DRIVE['pose_covariance_diagonal']
        odom.twist.covariance[::7] = DRIVE['twist_covariance_diagonal']
        odom.twist.twist.linear.x = float(speeds[0] + speeds[1]) * RADIUS / 2
        odom.twist.twist.angular.z = float(speeds[1] - speeds[0]) * RADIUS / SEPARATION
        tf = TransformStamped(header=odom.header, child_frame_id='base_footprint')
        tf.transform.translation.x, tf.transform.translation.y = self.x, self.y
        tf.transform.rotation = odom.pose.pose.orientation
        self.tf.publish(TFMessage(transforms=[tf]))
        self.odom.publish(odom)
        joints = JointState(name=WHEELS, position=angles.tolist(), velocity=speeds.tolist())
        joints.header.stamp = stamp
        self.joints.publish(joints)

    def publish_truth(self, stamp, position, quaternion):
        pose = PoseStamped()
        pose.header.stamp, pose.header.frame_id = stamp, 'map'
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, position)
        o = pose.pose.orientation
        o.w, o.x, o.y, o.z = map(float, quaternion)
        self.truth.publish(pose)


def add_robots(stage):
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for name in NAMES:
            spot = UsdGeom.Xform.Define(stage, f'/World/{name}')  # its own prim: the robot's root keeps its transform
            spot.AddTranslateOp().Set(Gf.Vec3d(ROBOTS[name]['x'], ROBOTS[name]['y'], 0.0))
            spot.AddRotateZOp().Set(math.degrees(ROBOTS[name]['yaw']))
            robot = stage.DefinePrim(f'/World/{name}/robot', 'Xform')
            robot.GetReferences().AddReference(str(SIM / 'assets/waffle.usda'))


def main():
    if not omni.usd.get_context().open_stage(str(SIM / 'big_maze.usda')):
        raise RuntimeError('cannot open sim/big_maze.usda')
    stage = omni.usd.get_context().get_stage()
    add_robots(stage)

    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.core.rendering_manager import RenderingManager
    from isaacsim.core.simulation_manager import SimulationManager
    RenderingManager.set_dt(APP_DT)
    SimulationManager.enable_fabric(True)
    sim_time = [0.0]  # physics time: goes on over Stop -> Play, so /clock never jumps back

    def on_step(dt):
        sim_time[0] += dt

    steps = omni.physx.get_physx_interface().subscribe_physics_step_events(on_step)  # dropped = unsubscribed
    bodies = Articulation([f'/World/{name}/robot/{BASE}' for name in NAMES])
    robots = [Robot(name, Lidar(stage.GetPrimAtPath(f'/World/{name}/robot/{BASE}/base_scan/lidar'))) for name in NAMES]
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    app.update()
    wheels = bodies.get_dof_indices(WHEELS)
    print(f'SIM READY: {", ".join(NAMES)}', flush=True)

    start = log_wall = time.monotonic()
    log_sim = updates = 0
    while app.is_running():
        for robot in robots:
            robot.executor.spin_once(timeout_sec=0.0)
        if timeline.is_playing():
            bodies.set_dof_velocity_targets(np.array([r.wheel_speeds() for r in robots], np.float32), dof_indices=wheels)
        app.update()
        if not timeline.is_playing():
            start = time.monotonic() - sim_time[0]
            continue
        now = sim_time[0]
        nanoseconds = round(now * 1e9)
        stamp = Time(sec=nanoseconds // 10**9, nanosec=nanoseconds % 10**9)
        updates += 1
        if updates % ODOM_EVERY == 0:
            angles = bodies.get_dof_positions(dof_indices=wheels).numpy().astype(float)
            speeds = bodies.get_dof_velocities(dof_indices=wheels).numpy().astype(float)
            positions, quaternions = (a.numpy() for a in bodies.get_world_poses())  # w, x, y, z
        for i, robot in enumerate(robots):
            robot.now = now
            robot.clock.publish(Clock(clock=stamp))  # before the data: no stamp is ahead of the clock
            if updates % ODOM_EVERY == 0:
                robot.publish_odom(stamp, angles[i], speeds[i])
                robot.publish_truth(stamp, positions[i], quaternions[i])
            scan = robot.lidar.read(stamp)
            if scan is not None:
                robot.scan.publish(scan)
        ahead = now - (time.monotonic() - start)
        if ahead > 0:  # not faster than real time
            time.sleep(ahead)
        elif ahead < -0.1:  # too slow: forget the delay, no fast-forward later
            start = time.monotonic() - now
        wall = time.monotonic()
        if wall - log_wall > 10:
            print(f'real-time factor {(now - log_sim) / (wall - log_wall):.2f}', flush=True)
            log_wall, log_sim = wall, now
    del steps


try:
    main()
finally:
    app.close()
