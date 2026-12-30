"""Fleet dashboard on the PC: network, battery, position and gap of every robot, on http://localhost:3030.

  dashboard/start.sh sim                                     robots of sim/robots.yaml
  dashboard/start.sh real waffle1=10.0.0.11 waffle2=10.0.0.12   real robots, name=IP

It only listens: no topic is published, no robot is commanded. Every sample also goes to dashboard/logs/*.csv.
"""
import argparse
import base64
import csv
import json
import math
import os
import re
import subprocess
import sys
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Lock, Thread

import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
PORT = 3030
WINDOW = 5.0        # s of messages used for rate and longest silence
LOST_AFTER = 1.0    # s without odom: link lost
SLOW_SILENCE = 0.4  # s, longest odom silence in WINDOW that still counts as good (odom is 50 Hz)
SLOW_PING, SLOW_LOSS = 100.0, 2.0  # ms (95 %), % of the last pings
GOAL = {1: 'accepted', 2: 'driving', 3: 'canceling', 4: 'arrived', 5: 'canceled', 6: 'failed'}


class Link:
    """Arrival times of one topic."""

    def __init__(self):
        self.times = deque()
        self.last = None

    def hit(self, now):
        self.times.append(now)
        self.last = now

    def stats(self, now):
        """rate (Hz), longest silence in the window including the running one (s), age (s)."""
        while self.times and now - self.times[0] > WINDOW:
            self.times.popleft()
        if self.last is None:
            return None, None, None
        times = [*self.times, now]
        silence = max((b - a for a, b in zip(times, times[1:])), default=now - self.last)
        return len(self.times) / WINDOW, silence, now - self.last


def ping_stats(results):
    """results: round trips in ms, None = lost. -> 95 % round trip (ms), loss (%)"""
    if not results:
        return None, None
    good = sorted(r for r in results if r is not None)
    p95 = good[int(0.95 * (len(good) - 1))] if good else None
    return p95, 100.0 * (len(results) - len(good)) / len(results)


def verdict(age, silence, p95, loss):
    if age is None:
        return 'NONE'
    if age > LOST_AFTER:
        return 'LOST'
    if silence > SLOW_SILENCE or (p95 or 0) > SLOW_PING or (loss or 0) > SLOW_LOSS:
        return 'SLOW'
    return 'OK'


def compose(a, b):
    """Pose b (x, y, yaw) given in frame a, in a's parent frame."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], math.remainder(a[2] + b[2], math.tau)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Robot:
    def __init__(self, name, domain, ip):
        import rclpy
        from action_msgs.msg import GoalStatusArray
        from nav_msgs.msg import Odometry
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from sensor_msgs.msg import BatteryState, LaserScan
        from tf2_msgs.msg import TFMessage

        self.name, self.domain, self.ip, self.lock = name, domain, ip, Lock()
        self.odom, self.scan, self.pings = Link(), Link(), deque(maxlen=60)
        self.map_odom = self.odom_base = self.battery = None
        self.battery_at, self.speed, self.goal, self.delay = None, 0.0, 'no goal', None
        self.context = Context()
        self.context.init(domain_id=domain)
        self.node = rclpy.create_node('fleet_dashboard', context=self.context)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.node.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.node.create_subscription(TFMessage, '/tf', self.on_tf, 50)
        self.node.create_subscription(BatteryState, '/battery_state', self.on_battery, 10)
        self.node.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', self.on_goal, latched)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        Thread(target=self.executor.spin, daemon=True).start()
        if ip:
            Thread(target=self.ping, daemon=True).start()

    def ping(self):
        while True:
            start = time.monotonic()
            out = subprocess.run(['ping', '-n', '-c1', '-W1', self.ip], capture_output=True, text=True).stdout
            found = re.search(r'time=([\d.]+)', out)
            with self.lock:
                self.pings.append(float(found[1]) if found else None)
            time.sleep(max(0.0, 0.5 - (time.monotonic() - start)))

    def on_odom(self, msg):
        p, stamp = msg.pose.pose, msg.header.stamp
        with self.lock:
            self.odom.hit(time.monotonic())
            self.odom_base = p.position.x, p.position.y, yaw_of(p.orientation)
            self.speed = msg.twist.twist.linear.x
            # Real robots only: one-way delay plus the difference between the two clocks
            self.delay = 1000 * (time.time() - stamp.sec - stamp.nanosec * 1e-9) if self.ip else None

    def on_scan(self, _):
        with self.lock:
            self.scan.hit(time.monotonic())

    def on_tf(self, msg):
        for t in msg.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
                with self.lock:
                    v = t.transform.translation
                    self.map_odom = v.x, v.y, yaw_of(t.transform.rotation)

    def on_battery(self, msg):
        with self.lock:
            self.battery, self.battery_at = msg, time.monotonic()

    def on_goal(self, msg):
        with self.lock:
            self.goal = GOAL.get(msg.status_list[-1].status, 'unknown') if msg.status_list else 'no goal'

    def state(self, low):
        now = time.monotonic()
        with self.lock:
            rate, silence, age = self.odom.stats(now)
            scan_rate, _, scan_age = self.scan.stats(now)
            p95, loss = ping_stats(self.pings)
            pose = compose(self.map_odom, self.odom_base) if self.map_odom and self.odom_base else None
            battery = None
            if self.battery:
                percent = 100 * self.battery.percentage
                battery = {'percent': percent if math.isfinite(percent) else None, 'volt': self.battery.voltage,
                           'charging': self.battery.power_supply_status == 1, 'age': now - self.battery_at}
                battery['low'] = battery['percent'] is not None and battery['percent'] <= low
            return {'name': self.name, 'domain': self.domain, 'ip': self.ip, 'link': verdict(age, silence, p95, loss),
                    'odom_hz': rate, 'silence': silence, 'age': age, 'scan_hz': scan_rate, 'scan_age': scan_age,
                    'ping': p95, 'loss': loss, 'delay': self.delay, 'pose': pose, 'speed': self.speed,
                    'goal': self.goal, 'battery': battery}


def read_map(path):
    """Occupied cells of the map as text for the page: width, height, resolution, origin, one byte per cell."""
    info = yaml.safe_load(path.read_text())
    data = (path.parent / info['image']).read_bytes()
    head = re.match(rb'P5\s+(?:#.*\n\s*)*(\d+)\s+(?:#.*\n\s*)*(\d+)\s+(?:#.*\n\s*)*(\d+)\s', data)
    w, h = int(head[1]), int(head[2])
    cells = data[head.end():head.end() + w * h]
    return {'w': w, 'h': h, 'res': info['resolution'], 'origin': info['origin'][:2],
            'cells': base64.b64encode(cells).decode()}


def gaps(states):
    """Distance between the robot centres to the robot in front, in the order given."""
    for i, s in enumerate(states):
        front = states[i - 1]['pose'] if i else None
        s['gap'] = math.dist(front[:2], s['pose'][:2]) if front and s['pose'] else None
    return states


class Page(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def do_GET(self):
        hosts = (f'localhost:{PORT}', f'127.0.0.1:{PORT}')
        body, kind = {'/': ((HERE / 'index.html').read_bytes, 'text/html'),
                      '/map': (lambda: json.dumps(self.server.map).encode(), 'application/json'),
                      '/state': (lambda: json.dumps(self.server.state).encode(), 'application/json'),
                      }.get(self.path, (None, None))
        if self.headers.get('Host') not in hosts or body is None:
            return self.send_error(404)
        body = body()
        self.send_response(200)
        self.send_header('Content-Type', kind + '; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)


def fleet(args):
    """[(name, domain, ip)] and the ROS environment for the chosen mode."""
    for key in ('ROS_LOCALHOST_ONLY', 'ROS_STATIC_PEERS', 'FASTDDS_DEFAULT_PROFILES_FILE', 'ROS_DOMAIN_ID'):
        os.environ.pop(key, None)
    os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'
    if args.mode == 'sim':
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
        robots = yaml.safe_load((REPO / 'sim/robots.yaml').read_text())
        return [(n, robots[n]['domain'], None) for n in args.robots or robots]
    sys.path.insert(0, str(REPO / 'ros_ws/src/turtlebot3_manipulation_bringup'))
    from waffle_identity import DOMAINS
    chosen = [r.split('=', 1) for r in args.robots]
    if not chosen or any(len(r) != 2 or r[0] not in DOMAINS for r in chosen):
        raise SystemExit(f'real needs name=IP for each robot, names: {", ".join(DOMAINS)}')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'SUBNET'
    os.environ['ROS_STATIC_PEERS'] = ';'.join(ip for _, ip in chosen)
    os.environ['FASTDDS_DEFAULT_PROFILES_FILE'] = str(REPO / 'ros_ws/fastdds.xml')
    return [(n, DOMAINS[n], ip) for n, ip in chosen]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('mode', choices=['sim', 'real'])
    parser.add_argument('robots', nargs='*', help='driving order, leader first. sim: names, real: name=IP')
    parser.add_argument('--low', type=float, default=30.0, help='battery %% that counts as low (default 30)')
    args = parser.parse_args()
    chosen = fleet(args)
    robots = [Robot(*r) for r in chosen]
    server = ThreadingHTTPServer(('127.0.0.1', PORT), Page)
    server.map = read_map(REPO / 'maps/arena_1216_final.yaml')
    server.state = {'mode': args.mode, 'low': args.low, 'robots': []}
    Thread(target=server.serve_forever, daemon=True).start()
    (HERE / 'logs').mkdir(exist_ok=True)
    path = HERE / 'logs' / time.strftime(f'%Y%m%d-%H%M%S-{args.mode}.csv')
    print(f'http://localhost:{PORT}   log {path}', flush=True)
    with path.open('w', newline='') as f:
        log = csv.writer(f)
        log.writerow('time robot link odom_hz silence_s ping_p95_ms loss_pct x y yaw speed gap_m goal battery_pct volt'.split())
        try:
            while True:
                states = gaps([r.state(args.low) for r in robots])
                server.state = {'mode': args.mode, 'low': args.low, 'robots': states}
                now = f'{time.time():.2f}'
                for s in states:
                    b = s['battery'] or {}
                    row = [s['odom_hz'], s['silence'], s['ping'], s['loss'], *(s['pose'] or (None,) * 3), s['speed'], s['gap']]
                    log.writerow([now, s['name'], s['link'], *('' if v is None else f'{v:.3f}' for v in row), s['goal'],
                                  *('' if b.get(k) is None else f'{b[k]:.2f}' for k in ('percent', 'volt'))])
                f.flush()
                time.sleep(0.5)
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
