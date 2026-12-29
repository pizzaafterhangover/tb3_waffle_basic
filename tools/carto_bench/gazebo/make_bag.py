"""Drive the real arena map in Gazebo and record a bag with the errors of the real robot, for replay by run.py.

usage: make_bag.py OUT_BAG [--laps N] [--seed N] [--speed M/S] [--turn RAD/S] [--pause SEC]
Where the numbers come from:
- arena walls: src/lessons/20-task-allocation/arena/arena_1216_final (map of the real arena)
- lidar: real bags missioncat_1211_* (10 Hz, 400 beams, clockwise, 7 mm noise, rear blocked by the arm)
- wheel odometry: LogiCat_drive_report (body turns 86 % left / 93 % right of the wheels, 0.6 deg/s drift to the right,
  wheels count 0-10 % too much distance); the same bags give 80-88 % left and 92 % right against the gyro
Not reproduced: people and other robots, glossy walls, collisions, Wi-Fi.
Runs on its own ROS domain and Gazebo partition, so it cannot reach a real robot.
CARTO_LIVE=1 opens it to the network on domain 90, for Cartographer on the Pi (see live.py).
"""
import argparse
import math
import os
import re
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

# A switch, not a domain number: the shells on the PC and the Pi export the domains of real robots.
LIVE = os.environ.get('CARTO_LIVE') == '1'
os.environ.update(ROS_DOMAIN_ID='90' if LIVE else '91', GZ_PARTITION='carto_bench',
                  ROS_AUTOMATIC_DISCOVERY_RANGE='SUBNET' if LIVE else 'LOCALHOST')

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
import yaml  # noqa: E402
from ament_index_python.packages import get_package_share_directory  # noqa: E402
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster  # noqa: E402

SHARE = get_package_share_directory('nav2_minimal_tb3_sim')
LESSONS = Path(__file__).resolve().parents[2] / 'src/lessons'
sys.path.insert(0, str(LESSONS / '19-open-rmf'))
from arena_map import GRAPH20, wall_boxes  # noqa: E402

POINTS = [v[:2] for v in yaml.safe_load(GRAPH20.read_text())['levels']['L1']['vertices']]
START, LOOP = POINTS[0], POINTS[8:20]  # home1, then the clockwise lane loop
BEAMS, SECTORS = 400, 10  # Gazebo scans at 100 Hz; each real 10 Hz scan is built from 10 consecutive slices
LIDAR = (-.024, 0., .122)  # base_scan in the robot URDF
# Percent of beams without a return / hitting the robot itself, per 10 degrees from the front, counter-clockwise.
BLOCKED = [1, 2, 1, 1, 3, 1, 3, 0, 2, 0, 0, 0, 0, 0, 92, 84, 61, 86, 55, 93, 34, 3, 1, 2, 4, 6, 1, 1, 1, 6, 1, 4, 0, 3, 1, 3]
SELF_HIT = {15: 10, 16: 20, 17: 13, 18: 24, 19: 7}
TOPICS = ['/clock', '/scan', '/odom', '/tf', '/tf_static', '/ground_truth']


def replace(text, pattern, new):
    text, n = re.subn(pattern, lambda m: new, text, flags=re.S)
    assert n == 1, f'{pattern!r} matched {n} times; the simulator model changed'
    return text


def robot_sdf():
    text = subprocess.run(['xacro', SHARE + '/urdf/gz_waffle.sdf.xacro'], check=True, capture_output=True, text=True).stdout
    head, lidar = text.split('type="gpu_lidar"') if 'type="gpu_lidar"' in text else re.split(r'(?=<sensor[^>]*gpu_lidar)', text)
    lidar, tail = lidar.split('</sensor>', 1)
    lidar = replace(lidar, r'<update_rate>.*?</update_rate>', '<update_rate>100</update_rate>')
    lidar = replace(lidar, r'<samples>.*?</samples>', '<samples>400</samples>')
    lidar = replace(lidar, r'<max_angle>.*?</max_angle>', f'<max_angle>{2 * math.pi * 399 / 400:.6f}</max_angle>')
    lidar = replace(lidar, r'<min>.*?</min>', '<min>0.05</min>')
    lidar = replace(lidar, r'<max>.*?</max>', '<max>12.0</max>')
    lidar = replace(lidar, r'<stddev>.*?</stddev>', '<stddev>0.007</stddev>')
    lidar = replace(lidar, r'<pose>.*?</pose>', f'<pose>{LIDAR[0]} 0 {LIDAR[2] + .01} 0 0 0</pose>')
    # The sensor now sits where the model draws its lidar body.
    head = replace(head, r'<visual name="lidar_sensor_visual">.*?</visual>', '')
    truth = '''<plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <odom_frame>world</odom_frame><robot_base_frame>base_footprint</robot_base_frame>
      <odom_topic>truth_odom</odom_topic><tf_topic>truth_tf</tf_topic><odom_publish_frequency>50</odom_publish_frequency>
    </plugin></model>'''
    joined = head + ('type="gpu_lidar"' if 'type="gpu_lidar"' not in lidar else '') + lidar + '</sensor>' + tail
    cut = joined.rindex('</model>')
    return joined[:cut] + truth + joined[cut + len('</model>'):]


def world_sdf():
    text = subprocess.run(['xacro', SHARE + '/worlds/tb3_sandbox.sdf.xacro', 'headless:=true'], check=True,
                          capture_output=True, text=True).stdout
    shapes = ''
    for i, (x0, y0, x1, y1) in enumerate(wall_boxes()):
        for kind in ('collision', 'visual'):
            shapes += (f'<{kind} name="{kind}_{i}"><pose>{(x0 + x1) / 2} {(y0 + y1) / 2} 0.105 0 0 0</pose>'
                       f'<geometry><box><size>{x1 - x0} {y1 - y0} 0.21</size></box></geometry></{kind}>')
    text = replace(text, r'<model name="turtlebot3_world">.*</model>',
                   f'<model name="arena"><static>1</static><link name="walls">{shapes}</link></model>')
    # 100 Hz scans need a step that divides 10 ms.
    return replace(text, r'<max_step_size>.*?</max_step_size>', '<max_step_size>0.0025</max_step_size>')


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Driver:
    def __init__(self, node, laps, seed, speed, turn, pause):
        self.speed, self.turn, self.pause = speed, turn, pause
        self.corner, self.wait_until = False, 0.0
        self.pose, self.scans, self.last_clock = None, 0, 0.0
        self.random = np.random.default_rng(seed)
        self.steps = [('go', p) for _ in range(laps) for p in LOOP] + [('go', LOOP[0]), ('go', START)]
        # Spin in place, left and right, on the first lap: rotation is the hard case for scan matching.
        for i, turn in ((0, 1), (3, -1), (6, 1), (9, -1)):
            self.steps.insert(self.steps.index(('go', LOOP[i])) + 1, ('spin', turn))
        angle = np.arange(BEAMS)[::-1] * 360 / BEAMS // 10
        self.blocked = self.random.random(BEAMS) * 100 < np.array(BLOCKED)[angle.astype(int)]
        self.self_hit = self.random.random(BEAMS) * 100 < np.array([SELF_HIT.get(int(a), 0) for a in angle])
        self.slices = []
        self.odom_pose = [0.0, 0.0, 0.0]
        self.new_floor()
        self.odom = node.create_publisher(Odometry, '/odom', 50)
        self.tf = TransformBroadcaster(node)
        self.spin_left = None
        self.cmd = node.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.scan = node.create_publisher(LaserScan, '/scan', 10)
        self.clock = node.create_publisher(Clock, '/clock', 10)
        self.truth = node.create_publisher(PoseStamped, '/ground_truth', 50)
        node.create_subscription(LaserScan, '/scan_raw', self.on_scan, qos_profile_sensor_data)
        node.create_subscription(Clock, '/clock_raw', self.on_clock, qos_profile_sensor_data)
        node.create_subscription(Odometry, '/truth_odom', self.on_truth, 50)

    def on_clock(self, m):  # Gazebo sends ~333 Hz; a robot has no such load
        t = m.clock.sec + m.clock.nanosec * 1e-9
        if t - self.last_clock >= 0.016:
            self.last_clock = t
            self.clock.publish(m)

    def new_floor(self):
        """Pick the wheel error for the next leg; it changes with the floor and the load on the wheels."""
        self.left, self.right = self.random.normal(0.86, 0.03), self.random.normal(0.93, 0.01)
        self.distance = self.random.uniform(1.0, 1.1)

    def on_scan(self, m):
        ranges = np.array(m.ranges, dtype=np.float32)[::-1]  # the real lidar turns clockwise
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.slices and not 0.009 < stamp - self.slices[-1][0] < 0.011:
            self.slices = []  # a slice was lost, start the turn again
        self.slices.append((stamp, m.header.stamp, ranges))
        if len(self.slices) < SECTORS:
            return
        turn = np.stack([r for _, _, r in self.slices])
        ranges = turn[np.arange(BEAMS) * SECTORS // BEAMS, np.arange(BEAMS)]
        ranges[~np.isfinite(ranges) | self.blocked] = 0.0
        # The arm is 0.05-0.08 m away in four real bags. Bags recorded before 2026-12-23 16:00 wrongly have it at 0.2 m.
        ranges[self.self_hit] = self.random.normal(0.065, 0.005, self.self_hit.sum())
        step = 2 * math.pi / BEAMS
        out = LaserScan(angle_min=2 * math.pi - step, angle_max=0.0, angle_increment=-step,
                        time_increment=0.1 / BEAMS, scan_time=0.1, range_min=0.05, range_max=12.0)
        out.header.stamp = self.slices[0][1]
        out.header.frame_id = 'base_scan'
        out.ranges = ranges.tolist()
        out.intensities = [0.0] * BEAMS
        self.slices = []
        self.scan.publish(out)
        self.scans += 1

    def on_truth(self, m):
        out = PoseStamped(pose=m.pose.pose)
        out.header.stamp = m.header.stamp
        out.header.frame_id = 'world'
        self.truth.publish(out)
        p = m.pose.pose
        previous, self.pose = self.pose, (p.position.x, p.position.y, yaw(p.orientation))
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if previous:
            turn = wrap(self.pose[2] - previous[2])
            forward = ((self.pose[0] - previous[0]) * math.cos(self.pose[2])
                       + (self.pose[1] - previous[1]) * math.sin(self.pose[2]))
            if self.spin_left is not None:
                self.spin_left -= abs(turn)
            self.publish_odom(m.header.stamp, forward, turn, stamp - self.truth_time)
        self.truth_time = stamp

    def publish_odom(self, stamp, forward, turn, dt):
        """What the wheel encoders would report for this body motion."""
        wheel_turn = turn / (self.left if turn > 0 else self.right)
        if forward > 0.05 * dt:  # the body drifts right while driving and the encoders do not see it
            wheel_turn += math.radians(0.6) * dt
        x, y, a = self.odom_pose
        x += forward * self.distance * math.cos(a + wheel_turn / 2)
        y += forward * self.distance * math.sin(a + wheel_turn / 2)
        self.odom_pose = [x, y, wrap(a + wheel_turn)]
        t = TransformStamped(child_frame_id='base_footprint')
        t.header.stamp, t.header.frame_id = stamp, 'odom'
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(self.odom_pose[2] / 2), math.cos(self.odom_pose[2] / 2)
        o = Odometry(header=t.header, child_frame_id='base_footprint')
        o.pose.pose.position.x, o.pose.pose.position.y = x, y
        o.pose.pose.orientation = t.transform.rotation
        o.twist.twist.linear.x, o.twist.twist.angular.z = forward * self.distance / dt, wheel_turn / dt
        self.odom.publish(o)
        self.tf.sendTransform(t)

    def step(self):
        """Send one command; False when the route is finished."""
        v = w = 0.0
        if self.steps and self.last_clock >= self.wait_until:
            kind, target = self.steps[0]
            if kind == 'spin':
                self.spin_left = 2 * math.pi if self.spin_left is None else self.spin_left
                w = self.turn * target
                if self.spin_left <= 0:
                    self.spin_left = None
                    self.wait_until = self.last_clock + self.pause
                    self.steps.pop(0)
                    self.new_floor()
            else:
                dx, dy = target[0] - self.pose[0], target[1] - self.pose[1]
                error = wrap(math.atan2(dy, dx) - self.pose[2])
                if math.hypot(dx, dy) < 0.04:
                    self.steps.pop(0)
                    self.new_floor()
                else:
                    w = max(-self.turn, min(self.turn, 2.0 * error))
                    v = self.speed if abs(error) < 0.3 else 0.0
                    if self.pause:  # finish the turn on the spot, then stand still before driving on
                        self.corner |= abs(error) > math.pi / 4
                        if self.corner:
                            v = 0.0
                            if abs(error) < 0.05:
                                self.corner, self.wait_until = False, self.last_clock + self.pause
        msg = TwistStamped()
        msg.twist.linear.x, msg.twist.angular.z = v, w
        self.cmd.publish(msg)
        return bool(self.steps)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('out')
    p.add_argument('--laps', type=int, default=2)
    p.add_argument('--seed', type=int, default=0, help='another seed gives other wheel errors')
    p.add_argument('--speed', type=float, default=0.2, help='m/s, the robot can do 0.26')
    p.add_argument('--turn', type=float, default=0.8, help='rad/s, the robot can do 1.82')
    p.add_argument('--pause', type=float, default=0.0, help='seconds to stand still after every corner and spin')
    args = p.parse_args()
    if os.path.exists(args.out):
        sys.exit(f'{args.out} already exists')
    tmp = tempfile.mkdtemp()
    os.environ['GZ_SIM_RESOURCE_PATH'] = os.path.dirname(SHARE)
    open(f'{tmp}/world.sdf', 'w').write(world_sdf())
    open(f'{tmp}/robot.sdf', 'w').write(robot_sdf())
    bridge = [('scan_raw', 'scan', 'sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan', 'GZ_TO_ROS'),
              ('clock_raw', 'clock', 'rosgraph_msgs/msg/Clock', 'gz.msgs.Clock', 'GZ_TO_ROS'),
              ('truth_odom', 'truth_odom', 'nav_msgs/msg/Odometry', 'gz.msgs.Odometry', 'GZ_TO_ROS'),
              ('cmd_vel', 'cmd_vel', 'geometry_msgs/msg/TwistStamped', 'gz.msgs.Twist', 'ROS_TO_GZ')]
    open(f'{tmp}/bridge.yaml', 'w').write(''.join(
        f'- ros_topic_name: "/{r}"\n  gz_topic_name: "/{g}"\n  ros_type_name: "{rt}"\n  gz_type_name: "{gt}"\n  direction: {d}\n'
        for r, g, rt, gt, d in bridge))
    log = open(f'{tmp}/log.txt', 'w')
    procs = []

    def start(cmd):
        procs.append(subprocess.Popen(cmd, stdout=log, stderr=log, stdin=subprocess.DEVNULL, start_new_session=True))

    rclpy.init()
    node = rclpy.create_node('make_bag')
    try:
        start(['gz', 'sim', '-s', '-r', '--headless-rendering', f'{tmp}/world.sdf'])
        start(['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge', '--ros-args', '-p', f'config_file:={tmp}/bridge.yaml'])
        subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-world', 'default', '-name', 'waffle', '-file', f'{tmp}/robot.sdf',
                        '-x', str(START[0]), '-y', str(START[1]), '-z', '0.01'], check=True, stdout=log, stderr=log, timeout=60)
        static = StaticTransformBroadcaster(node)
        frames = []
        for parent, child, xyz in (('base_footprint', 'base_link', (0., 0., .010)), ('base_link', 'imu_link', (0., 0., .068)),
                                   ('base_link', 'base_scan', LIDAR)):
            t = TransformStamped()
            t.header.frame_id, t.child_frame_id = parent, child
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
            t.transform.rotation.w = 1.0
            frames.append(t)
        static.sendTransform(frames)
        driver = Driver(node, args.laps, args.seed, args.speed, args.turn, args.pause)
        end = time.monotonic() + 30
        while (driver.pose is None or driver.scans < 20) and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        if driver.pose is None or driver.scans < 20:
            raise RuntimeError(f'no pose or scan from Gazebo ({driver.scans} scans), see {log.name}')
        start(['ros2', 'bag', 'record', '-s', 'mcap', '-o', args.out, '--topics', *TOPICS])
        end = time.monotonic() + 3
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        began, sim0, next_cmd = time.monotonic(), driver.last_clock, 0.0
        while time.monotonic() - began < 300 * args.laps * max(1, 0.2 / args.speed, 0.8 / args.turn):
            rclpy.spin_once(node, timeout_sec=0.02)
            if time.monotonic() >= next_cmd:
                next_cmd = time.monotonic() + 0.05
                if not driver.step():
                    break
        else:
            raise RuntimeError(f'route not finished, stuck near {driver.pose}')
        rate = (driver.last_clock - sim0) / (time.monotonic() - began)
        print(f'finished in {time.monotonic() - began:.0f} s, end pose {driver.pose}, real-time factor {rate:.3f}')
        if rate < 0.95:
            print('WARNING: Gazebo ran slower than real time; record again')
    finally:
        for proc in reversed(procs):
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
        for proc in procs:
            try:
                proc.wait(15)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
