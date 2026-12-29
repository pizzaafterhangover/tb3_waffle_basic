#!/usr/bin/env python3
"""Drives tb3_nav2 (ros_ws, launch file and tree unchanged) in Gazebo on the walls of my_map2 and scores the true position.

  python3 lab.py VARIANT SEED --domain D [--cores 4,5] [--course loop|wall] [--pi]     one drive -> out/VARIANT_COURSE_SEED[_pi].json, .npz, .log
  python3 lab.py test                                                               check the scoring
VARIANT is a name in variants.json: {"name": {"FollowPath.batch_size": 500, ...}}; keys are paths in nav2.yaml, FollowPath. is short for the MPPI block.
Everything runs on the wall clock, as on the robot. --pi: Gazebo here, Nav2 on the Pi (PI and PEERS come from the environment).
Boxes and people are drawn into the scan, not into Gazebo: nothing is pushed, only the gap to the body is measured.
"""
import argparse, json, math, os, shutil, signal, subprocess, sys, tempfile, time, traceback
from collections import deque
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
PACKAGE = Path('/home/pa28/workspaces/ros_ws/src/nav2')
BASE = Path(os.environ.get('MPPI_BASE', HERE / 'base.yaml'))  # copy of the user's nav2.yaml of 2026-12-28 18:00
sys.path[:0] = [str(HERE.parent), str(HERE.parents[1] / 'carto_bench/gazebo'), str(HERE.parents[1] / 'src/lessons/19-open-rmf')]
from drive import clearance, halts, off_path, outline  # noqa: E402

DOMAINS = {*range(80, 96)}  # 33, 67-70 and 78 are real robots
R90, R180 = math.pi / 2, math.pi
# x, y, yaw, seconds allowed. The first one is the leg on which the real robot left its path on 2026-12-28.
LOOP = [(-.18, 1.12, R90), (1.0, .55, 0), (2.2, 1.35, R90), (2.5, 2.8, R90), (1.85, 3.45, R90), (.5, 2.7, R180), (.1, 3.7, R90), (.1, 1.1, -R90), (0, 0, 0)]
WALL = [(1.0, .5, 0), (2.85, .6, 0), (2.85, 1.05, R90), (2.2, .1, 0), (.36, .1, R180), (.5, 1.45, R90), (-.19, 1.3, R180), (0, 0, 0)]  # 25-40 cm from a wall
# The old map arena_real_1 lies on my_map2 in two ways, because the arena looks the same after half a turn (walls within 5 cm: 95.5 % and 94.8 %).
OLD = {'a': (2.838, .243, math.radians(91.93)), 'b': (-.237, 3.669, math.radians(271.93))}
SIX = [(.632, .038, 1.566), (3.600, -.030, 1.585), (3.630, 1.830, 1.553), (-.092, 2.984, -1.551), (-.095, 1.090, -1.576), (.632, .038, 1.566)]  # my_route_36.yaml, lap.py stopped at 4 on 2026-12-24 16:51
NOOK = [(2.14, .48, R90), (2.16, 1.14, R90), (3.57, -.07, R90), (2.14, .48, R90), (2.14, 1.09, R90), (2.14, .48, -R90)]  # the slot of 17:42: in as far as then and out, in to its middle and out


def placed(goals, way):
    x, y, t = OLD[way]
    c, s = math.cos(t), math.sin(t)
    return [(x + c * a - s * b, y + s * a + c * b, math.remainder(g + t, math.tau)) for a, b, g in goals]


# _r: the walls of the real map arena_real_1 itself, _s: the Gazebo arena that was there before (arena_1216_final), moved onto the real map: 94 % of the walls within 5 cm.
REAL_MAP = Path('~/maps/arena_real_1.yaml').expanduser()
SIM_ARENA, SIM_AT = HERE.parents[1] / 'src/lessons/20-task-allocation/arena/arena_1216_final.yaml', (.300, .042, math.radians(.39))  # real -> 1216


COURSES = {'home': LOOP[7:9] * 4, 'loop': LOOP, 'wall': WALL, 'box': [], **{f'{n}_{w}': placed(g, w) for n, g in (('six', SIX), ('nook', NOOK)) for w in 'ab'}, **{f'{n}_{w}': g for n, g in (('six', SIX), ('nook', NOOK)) for w in 'rs'}}
# The user's own waypoints of 2026-12-29 and the two places beside a wall where the real robot stood still that day.
COURSES |= {'user_r': [(-.047, 1.153, 1.53), (-.033, 2.996, 1.57), (1.378, 1.908, -1.382), (3.627, 1.831, -1.572), (2.127, 1.157, 1.536), (3.575, -.093, -1.572), (.652, -.078, 1.549)],
            'closed_r': [(2.10, 1.30, 1.536)], 'stuckA_r': [(-.033, 2.996, 1.57)], 'stuckB_r': [(3.600, -.130, -1.54)]}
STARTS = {'stuckA_r': (.065, 1.06, math.radians(-42)), 'stuckB_r': (2.29, 1.06, math.radians(-30))}
BOX = [(0.0, 0.0, 0), (.2, 1.45, R90), (.2, .1, -R90)]  # then a box in the way, then a person who crosses
LIMIT = int(os.environ.get('LIMIT', 60))


def make_prefix(folder, variant, course='loop', rear=True):
    """An ament prefix with the user's package, only nav2.yaml changed. Returns the changes that were made."""
    changes = {} if variant == 'base' else json.loads((HERE / 'variants.json').read_text())[variant]
    params = yaml.safe_load(BASE.read_text())
    if course in STARTS:
        params['amcl']['ros__parameters']['initial_pose'] = dict(zip(('x', 'y', 'z', 'yaw'), (*STARTS[course][:2], 0.0, STARTS[course][2])))
    shim, tree, launch = changes.pop('shim', None), changes.pop('tree', 'original'), changes.pop('launch', None)
    for key, value in changes.items():
        path = (['controller_server', 'ros__parameters', *key.split('.')] if key.startswith('FollowPath') else
                [key.split('.')[0]] * 2 + ['ros__parameters', *key.split('.')[1:]] if '_costmap.' in key else
                [key.split('.')[0], 'ros__parameters', *key.split('.')[1:]])
        at = params
        for part in path[:-1]:
            at = at.setdefault(part, {})
        at[path[-1]] = value
    if shim:  # RotationShimController in front of MPPI: turns on the spot first, hands over to MPPI if it cannot
        control = params['controller_server']['ros__parameters']
        control['FollowPath'] = {'plugin': 'nav2_rotation_shim_controller::RotationShimController', **shim, 'primary_controller': control['FollowPath']}
        changes = {**{k.replace('FollowPath.', 'FollowPath.primary_controller.', 1): v for k, v in changes.items()}, **{f'FollowPath.{k}': v for k, v in shim.items()}}
    share = folder / 'share/tb3_nav2'
    for part in ('launch', 'map', 'config'):
        shutil.copytree(PACKAGE / part, share / part)
    (share / 'config/nav2.yaml').write_text(yaml.safe_dump(params, sort_keys=False))
    if tree != 'package':  # a behaviour tree of this folder, else the one before 2026-12-29; 'package': the one that is in ros_ws now
        shutil.copy(PACKAGE.parents[1] / '.backup-20261228-mppi/navigate.xml' if tree == 'original' else HERE / tree, share / 'config/navigate.xml')
    if launch:
        shutil.copy(HERE / launch, share / 'launch/nav2.launch.py')
    if not rear:  # the launch file before 2026-12-28 18:42, without the filter for the directions behind the arm
        shutil.copy('/home/pa28/workspaces/ros_ws/.backup-20261228-mppi/nav2.launch.py', share / 'launch')
    if course[-2:] in ('_r', '_s'):  # the same file name, so the launch file stays as it is
        shutil.copy(REAL_MAP.with_suffix('.pgm'), share / 'map')
        shutil.copy(REAL_MAP, share / 'map/my_map2.yaml')
    index = folder / 'share/ament_index/resource_index/packages'
    index.mkdir(parents=True)
    (index / 'tb3_nav2').touch()
    return changes


def zigzag(track):
    """Changes of turning direction (beyond 0.08 rad/s, over 0.2 s) per driven metre."""
    if len(track) < 30:
        return 0.0
    t = track[::10]
    w = np.diff(np.unwrap(t[:, 3])) / np.diff(t[:, 0])
    s = np.sign(w[np.abs(w) > .08])
    way = np.linalg.norm(np.diff(t[:, 1:3], axis=0), axis=1).sum()
    return float((np.diff(s) != 0).sum() / max(way, .2))


class Obstacle:
    """A round thing of radius r in the scan: still at a, or walking from a to b."""
    def __init__(self, a, b=None, r=.12, speed=.4):
        self.a, self.b, self.r, self.speed, self.t0 = np.array(a, float), None if b is None else np.array(b, float), r, speed, time.time()

    def at(self, t):
        if self.b is None:
            return self.a
        way = self.b - self.a
        return self.a + way * min(1.0, max(0.0, t - self.t0) * self.speed / np.linalg.norm(way))


def ray_circle(origin, angles, centre, r):
    d = np.asarray(centre) - origin
    along, across = np.cos(angles) * d[0] + np.sin(angles) * d[1], np.cos(angles) * d[1] - np.sin(angles) * d[0]
    out = np.full(len(angles), np.inf)
    hit = (np.abs(across) < r) & (along > 0)
    out[hit] = along[hit] - np.sqrt(r * r - across[hit] ** 2)
    return out


def body_gap(pose, centre, r):
    x, y, a = pose
    dx, dy = centre[0] - x, centre[1] - y
    u, v = math.cos(a) * dx + math.sin(a) * dy, math.cos(a) * dy - math.sin(a) * dx
    return math.hypot(max(0, -.205 - u, u - .125), max(0, abs(v) - .16)) - r


def test():
    d = ray_circle(np.zeros(2), np.array([0, math.pi, .3]), (1, 0), .1)
    assert abs(d[0] - .9) < 1e-9 and np.isinf(d[1:]).all()
    assert abs(body_gap((0, 0, 0), (1, 0), .1) - .775) < 1e-9 and abs(body_gap((0, 0, R180), (1, 0), .1) - .695) < 1e-9 and body_gap((0, 0, 0), (0, 0), .1) < 0
    t = np.arange(0, 20, .02)
    assert zigzag(np.c_[t, .2 * t, 0 * t, .2 * np.sin(2 * t)]) > 2 and zigzag(np.c_[t, .2 * t, 0 * t, .1 * t]) == 0
    with tempfile.TemporaryDirectory() as tmp:
        make_prefix(Path(tmp), 'base')
        assert yaml.safe_load(Path(tmp, 'share/tb3_nav2/config/nav2.yaml').read_text()) == yaml.safe_load(BASE.read_text())
    assert sorted(tuple(round(v, 3) for v in b) for b in thin([(0, 0, .1, .05), (.05, .05, .1, .1)], .05)) == [(.02, .02, .08, .03), (.07, .02, .08, .08)]
    print('ok')


def thin(boxes, step):
    """Walls 1 cm thick through the middle of the map cells. Lidar hits lie around the middle of a cell, so walls that
    fill the cells stand half a cell too far out and push AMCL by as much (measured: 4 cm at 5 cm cells)."""
    x0, y0 = min(b[0] for b in boxes), min(b[1] for b in boxes)
    cells = {(i, j) for a, b, c, d in boxes for i in range(round((a - x0) / step), round((c - x0) / step)) for j in range(round((b - y0) / step), round((d - y0) / step))}
    out = []
    def add(i, j, k, m):
        out.append((x0 + (i + .5) * step - .005, y0 + (j + .5) * step - .005, x0 + (k + .5) * step + .005, y0 + (m + .5) * step + .005))
    def run(i, j, di, dj):  # how far the wall goes on in one direction
        n = 0
        while (i + (n + 1) * di, j + (n + 1) * dj) in cells:
            n += 1
        return n
    for i, j in sorted(cells):
        for di, dj in ((1, 0), (0, 1)):
            if (i - di, j - dj) not in cells:  # the start of a run
                n = run(i, j, di, dj)
                # across a thick wall: every cell already lies in a longer run the other way
                if n and all(run(i + k * di, j + k * dj, dj, di) + run(i + k * di, j + k * dj, -dj, -di) > n for k in range(n + 1)):
                    continue
                if n or not {(i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)} & cells:
                    add(i, j, i + n * di, j + n * dj)
        for dj in (1, -1):  # cells that touch at a corner only: no gap for the beams
            if (i + 1, j + dj) in cells and (i + 1, j) not in cells and (i, j + dj) not in cells:
                add(i, j, i + 1, j)
                add(i + 1, min(j, j + dj), i + 1, max(j, j + dj))
    return out


def drive(args, out, stem):
    import arena_map
    arena_map.MAP = {'_r': REAL_MAP, '_s': SIM_ARENA}.get(args.course[-2:], PACKAGE / 'map/my_map2.yaml')
    peers = os.environ.get('PEERS', '')
    import make_bag  # sets its own domain, so ours comes after it
    from make_bag import LIDAR, SHARE, Driver, robot_sdf, world_sdf, yaw
    if not args.thick:
        boxes = thin(list(arena_map.wall_boxes()), yaml.safe_load(Path(arena_map.MAP).read_text())['resolution'])
        make_bag.wall_boxes = lambda: boxes
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                      GZ_PARTITION=f'mppi_{args.domain}', GZ_SIM_RESOURCE_PATH=os.path.dirname(SHARE), ROS_LOG_DIR=f'/tmp/mppi_log_{args.domain}')
    os.environ.pop('ROS_STATIC_PEERS', None)
    if args.pi:
        os.environ['ROS_STATIC_PEERS'] = peers
    import rclpy
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
    from nav2_msgs.action import FollowWaypoints, NavigateToPose
    from nav2_msgs.msg import CollisionMonitorState
    from nav_msgs.msg import Path as PathMsg
    from rcl_interfaces.srv import GetParameters
    from rclpy.action import ActionClient
    from rclpy.parameter import parameter_value_to_python
    from std_srvs.srv import Trigger
    from tf2_ros import StaticTransformBroadcaster
    from locks import broken_ports

    class World(Driver):
        def __init__(self, node):
            self.track, self.commands, self.things, self.offset, self.delays = [], [], [], None, deque(maxlen=50)
            super().__init__(node, 1, args.seed, 0.0, 0.0, 0.0)
            node.destroy_publisher(self.clock)
            self.clock = SimpleNamespace(publish=lambda m: None)
            publish = self.scan.publish

            def with_things(m):
                sim = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                m.header.stamp = self.wall(sim)
                if args.arm:
                    ranges, angles = np.array(m.ranges), (m.angle_min + np.arange(len(m.ranges)) * m.angle_increment) % math.tau
                    slit = (angles > math.radians(190.5)) & (angles < math.radians(195))
                    u, full = self.random.random(slit.sum()), np.where(self.full[slit] > 0, self.full[slit], .5)
                    ranges[slit] = np.where(u < .85, .04, np.where(u < .97, full, np.maximum(full, .13) * (.5 + .5 * self.random.random(slit.sum()))))
                    m.ranges = ranges.tolist()
                if self.pose and self.things:
                    x, y, a = self.pose
                    origin = np.array([x + LIDAR[0] * math.cos(a), y + LIDAR[0] * math.sin(a)])
                    angles, ranges = m.angle_min + np.arange(len(m.ranges)) * m.angle_increment + a, np.array(m.ranges)
                    for thing in self.things:
                        d = ray_circle(origin, angles, thing.at(time.time()), thing.r)
                        seen = np.isfinite(d) & (ranges > .12) & (d < ranges)
                        ranges[seen] = d[seen]
                    m.ranges = ranges.tolist()
                publish(m)
            self.scan = SimpleNamespace(publish=with_things)
            self.wheels = node.create_publisher(TwistStamped, '/cmd_vel_robot', 10)
            node.create_subscription(TwistStamped, '/cmd_vel', self.as_firmware, 10)

        def new_floor(self):  # odometry.hpp of ros_ws: rotation from the IMU (1 % off), distance from the wheels
            super().new_floor()
            if not args.wheels:
                self.left = self.right = self.random.normal(1.0, .01)

        def publish_odom(self, stamp, forward, turn, dt):
            if not args.wheels and forward > .05 * dt:  # the IMU sees the drift to the right that the wheels miss
                turn -= math.radians(.6) * dt * self.left
            super().publish_odom(stamp, forward, turn, dt)

        def on_scan(self, m):
            if args.arm:
                raw = np.array(m.ranges, dtype=np.float32)[::-1]
                self.full = np.where(np.isfinite(raw), raw, 0.0)
            super().on_scan(m)

        def wall(self, sim):
            from builtin_interfaces.msg import Time
            t = sim + (self.offset or 0.0)
            return Time(sec=int(t), nanosec=int((t % 1) * 1e9))

        def as_firmware(self, m):  # drive.cpp of ros_ws sends whole steps of 0.01 m/s and 0.01 rad/s, rounded
            self.commands.append((time.time(), m.twist.linear.x, m.twist.angular.z))
            m.twist.linear.x, m.twist.angular.z = (math.floor(v * 100 + .5) / 100 for v in (m.twist.linear.x, m.twist.angular.z))
            self.wheels.publish(m)

        def on_truth(self, m):
            sim, now = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, time.time()
            self.first = getattr(self, 'first', (now, sim))
            self.last = (now, sim)
            # the smallest delay of the last second: Gazebo runs 1-2 % slow beside other drives and old stamps stop the robot
            self.delays.append(now - sim)
            self.offset = min(self.delays)
            m.header.stamp = self.wall(sim)
            super().on_truth(m)
            p = m.pose.pose
            self.track.append((now, p.position.x, p.position.y, yaw(p.orientation)))

    tmp, log, procs = tempfile.mkdtemp(prefix='mppi_'), open(f'{stem}.log', 'w'), []
    out['changes'] = make_prefix(Path(tmp, 'prefix'), args.variant, args.course, not args.norear)

    def start(cmd, cores=None, **more):
        procs.append(subprocess.Popen([*(['taskset', '-c', cores] if cores else []), *cmd], stdout=log, stderr=log, stdin=subprocess.DEVNULL, start_new_session=True, **more))
        return procs[-1]

    broken_ports()
    rclpy.init()
    node = rclpy.create_node('mppi_lab')
    try:
        end = time.monotonic() + 3
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        others = [n for n in node.get_node_names() if n != 'mppi_lab' and not n.startswith('_')]
        if others:
            raise RuntimeError(f'other nodes are on domain {args.domain}: {others}')
        world_text, walls = world_sdf(), outline(list(make_bag.wall_boxes()))
        if args.course[-2:] == '_s':
            x, y, a = SIM_AT
            c, si = math.cos(a), math.sin(a)
            assert world_text.count('<model name="arena"><static>1</static>') == 1
            world_text = world_text.replace('<model name="arena"><static>1</static>', f'<model name="arena"><static>1</static><pose>{-c * x - si * y} {si * x - c * y} 0 0 0 {-a}</pose>')
            walls = ((walls - [x, y]) @ np.array([[c, -si], [si, c]])).astype(np.float32)
        if args.film:
            import film
            world_text = film.with_camera(world_text)
        Path(tmp, 'world.sdf').write_text(world_text)
        Path(tmp, 'robot.sdf').write_text(robot_sdf())
        Path(tmp, 'bridge.yaml').write_text(''.join(
            f'- ros_topic_name: "/{r}"\n  gz_topic_name: "/{g}"\n  ros_type_name: "{rt}"\n  gz_type_name: "{gt}"\n  direction: {d}\n'
            for r, g, rt, gt, d in (('scan_raw', 'scan', 'sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan', 'GZ_TO_ROS'),
                                    ('truth_odom', 'truth_odom', 'nav_msgs/msg/Odometry', 'gz.msgs.Odometry', 'GZ_TO_ROS'),
                                    ('cmd_vel_robot', 'cmd_vel', 'geometry_msgs/msg/TwistStamped', 'gz.msgs.Twist', 'ROS_TO_GZ'))))
        # Gazebo and its helpers never need the network, also when Nav2 is on the Pi
        local = {k: v for k, v in os.environ.items() if k != 'ROS_STATIC_PEERS'}
        start(['gz', 'sim', '-s', '-r', '--headless-rendering', f'{tmp}/world.sdf'], args.cores, env=local)
        start(['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge', '--ros-args', '-p', f'config_file:={tmp}/bridge.yaml'], args.cores, env=local)
        if start(['ros2', 'run', 'ros_gz_sim', 'create', '-world', 'default', '-name', 'waffle', '-file', f'{tmp}/robot.sdf', '-z', '0.01', *(str(v) for p in zip(('-x', '-y', '-Y'), STARTS.get(args.course, (0, 0, 0))) for v in p)], env=local).wait(60):
            raise RuntimeError('the robot was not placed in Gazebo')
        if args.film:
            start([sys.executable, HERE / 'film.py', 'record', stem], env=local)
        static, frames = StaticTransformBroadcaster(node), []
        for parent, child, xyz in (('base_footprint', 'base_link', (0., 0., .010)), ('base_link', 'base_scan', LIDAR)):
            t = TransformStamped()
            t.header.frame_id, t.child_frame_id = parent, child
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
            t.transform.rotation.w = 1.0
            frames.append(t)
        static.sendTransform(frames)
        world, plans, monitor = World(node), [], []
        node.create_subscription(PathMsg, '/plan', lambda m: plans.append((time.time(), np.array([(p.pose.position.x, p.pose.position.y) for p in m.poses]).reshape(-1, 2))), 10)
        smooth = []  # what the smoother server makes of /plan, if it runs
        node.create_subscription(PathMsg, '/plan_smoothed', lambda m: smooth.append((time.time(), np.array([(p.pose.position.x, p.pose.position.y) for p in m.poses]).reshape(-1, 2))), 10)
        node.create_subscription(CollisionMonitorState, '/collision_monitor_state', lambda m: monitor.append((time.time(), m.action_type)), 10)
        from geometry_msgs.msg import PoseWithCovarianceStamped
        estimates = []  # what AMCL believes, with the arrival time and the true pose then
        node.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', lambda m: estimates.append((time.time(), m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w), *(world.pose or (0, 0, 0)))), 10)
        raw = {name: [] for name in ('cmd_vel_nav', 'cmd_vel_smoothed')}
        for name, into in raw.items():
            node.create_subscription(TwistStamped, '/' + name, lambda m, into=into: into.append((time.time(), m.twist.linear.x, m.twist.angular.z)), 20)
        client = ActionClient(node, NavigateToPose, 'navigate_to_pose')

        def spin_until(done, seconds, what=None):
            end = time.monotonic() + seconds
            while not done():
                if time.monotonic() > end:
                    if what:
                        raise RuntimeError(what)
                    return False
                rclpy.spin_once(node, timeout_sec=0.05)
            return True

        def call(kind, name, request, seconds):
            c = node.create_client(kind, name)
            try:
                f = c.call_async(request) if spin_until(c.service_is_ready, seconds) else None
                return f.result() if f and spin_until(f.done, seconds) else None
            finally:
                node.destroy_client(c)

        spin_until(lambda: world.pose and world.scans >= 20, 25, 'no pose or scan from Gazebo')
        if args.pi:  # pi.py starts the same launch file there, samples the CPU and stops with its input
            pi = [*os.environ['PI'].split()]
            subprocess.run([*pi, 'rm -rf /tmp/mppi_test/prefix; mkdir -p /tmp/mppi_test'], check=True, timeout=30)
            subprocess.run(f'tar -C {tmp} -cf - prefix -C {HERE} pi.py | ' + ' '.join(f"'{p}'" for p in [*pi, 'tar -C /tmp/mppi_test -xf -']), shell=True, check=True, timeout=30)
            nav = subprocess.Popen([*pi, f'python3 /tmp/mppi_test/pi.py {args.domain}'], stdin=subprocess.PIPE, stdout=open(f'{stem}.cpu', 'w'), stderr=log, start_new_session=True)
        else:
            nav = start(['ros2', 'launch', 'tb3_nav2', 'nav2.launch.py'], args.cores,
                        env={**os.environ, 'AMENT_PREFIX_PATH': f'{tmp}/prefix:' + os.environ['AMENT_PREFIX_PATH']})
        end = time.monotonic() + 60
        while not ((r := call(Trigger, '/lifecycle_manager_nav2/is_active', Trigger.Request(), 3)) and r.success):
            if time.monotonic() > end or nav.poll() is not None:
                raise RuntimeError('Nav2 did not become active')
            spin_until(lambda: False, .5)
        for key, value in out['changes'].items():  # Nav2 ignores a misplaced one without a word
            server = 'controller_server' if key.startswith('FollowPath') else key.split('.')[0]
            name = key if key.startswith('FollowPath') else key.split('.', 1)[1]
            r = call(GetParameters, f'/{server}/{server}/get_parameters' if server.endswith('costmap') else f'/{server}/get_parameters', GetParameters.Request(names=[name]), 10)
            got = parameter_value_to_python(r.values[0]) if r and r.values else None
            got = list(got) if isinstance(value, list) and got is not None else got
            if got is None or value is not None and got != value:
                raise RuntimeError(f'{key}: wanted {value}, the node has {got}')
        spin_until(client.server_is_ready, 20, 'no navigate_to_pose server')
        spin_until(lambda: False, 5 if args.pi else 2)

        def go(goal, watch=lambda: None, limit=LIMIT):
            msg = NavigateToPose.Goal()
            msg.pose.header.frame_id = 'map'
            msg.pose.pose.position.x, msg.pose.pose.position.y = map(float, goal[:2])
            msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(goal[2] / 2), math.cos(goal[2] / 2)
            began, seen = time.time(), []
            sent = client.send_goal_async(msg)
            spin_until(sent.done, 10, 'Nav2 does not answer')
            if not sent.result().accepted:
                return dict(status='rejected', began=began, ended=time.time())
            result = sent.result().get_result_async()

            def done():
                watch()
                return result.done()
            if spin_until(done, limit):
                status = 'ok' if result.result().status == GoalStatus.STATUS_SUCCEEDED else 'failed'
            else:
                spin_until(sent.result().cancel_goal_async().done, 5)
                status = 'timeout'
            return dict(status=status, began=began, ended=time.time())

        records = []

        def leg(goal, name, **more):
            r = go(goal, **more)
            x, y, a = world.pose
            r.update(goal=name, error_m=math.dist((x, y), goal[:2]), error_deg=abs(math.degrees(math.remainder(a - goal[2], math.tau))))
            track = np.array(world.track)
            part = track[(track[:, 0] >= r['began']) & (track[:, 0] <= r['ended'])]
            first = next((p for t, p in plans if t >= r['began'] and len(p) > 1 and math.dist(p[-1], goal[:2]) < .1), None)
            off = off_path(part, [(0, first)]) if first is not None else np.array([np.nan])
            near = np.linalg.norm(part[:, 1:3] - goal[:2], axis=1) < .15
            r.update(seconds=r['ended'] - r['began'], off_p95=float(np.percentile(off, 95)), off_max=float(np.max(off)), wall_min=float(clearance(part[::2], walls).min()),
                     driven=float(np.linalg.norm(np.diff(part[::5, 1:3], axis=0), axis=1).sum()), plan_length=float(np.linalg.norm(np.diff(first, axis=0), axis=1).sum()) if first is not None else None,
                     last_15cm_s=float(r['ended'] - part[near.argmax(), 0]) if near.any() else None, zigzag=zigzag(part), halts=halts(part, [(r['began'], r['ended'])]))
            records.append(r)
            print({k: round(v, 3) if isinstance(v, float) else v for k, v in r.items() if k not in ('began', 'ended')}, flush=True)
            world.new_floor()
            spin_until(lambda: False, .5)
            return r

        if COURSES[args.course] and not args.follow:
            for i, goal in enumerate(COURSES[args.course][:args.legs], 1):
                leg(goal, f'{args.course}{i}')
                if sum(r['status'] != 'ok' for r in records) == 3:  # hopeless, do not spend ten minutes on it
                    break
        if args.follow:
            follower = ActionClient(node, FollowWaypoints, 'follow_waypoints')
            spin_until(follower.server_is_ready, 10, 'no follow_waypoints server')
            msg, at, began = FollowWaypoints.Goal(), [], time.time()
            for x, y, a in COURSES[args.course]:
                p = PoseStamped()
                p.header.frame_id, p.pose.position.x, p.pose.position.y, p.pose.orientation.z, p.pose.orientation.w = 'map', x, y, math.sin(a / 2), math.cos(a / 2)
                msg.poses.append(p)
            sent = follower.send_goal_async(msg, feedback_callback=lambda f: (not at or at[-1][0] != f.feedback.current_waypoint) and at.append((f.feedback.current_waypoint, time.time(), world.pose)))
            spin_until(sent.done, 10, 'no answer from follow_waypoints')
            result = sent.result().get_result_async()
            spin_until(result.done, LIMIT * len(msg.poses))
            part = np.array(world.track)
            part = part[part[:, 0] > began]
            out['follow'] = dict(status=result.result().status if result.done() else 'timeout', missed=[getattr(w, 'index', None) for w in getattr(result.result().result, 'missed_waypoints', [])] if result.done() else None,
                                 seconds=time.time() - began, started=[(i, t - began) for i, t, _ in at], wall_min=float(clearance(part[::2], walls).min()),
                                 nearest_cm=[round(100 * float(np.hypot(part[:, 1] - g[0], part[:, 2] - g[1]).min()), 1) for g in COURSES[args.course]])
            print(out['follow'], flush=True)
            records.append(dict(goal='follow', status='ok' if out['follow']['status'] == 4 and not out['follow']['missed'] else 'failed', began=began, ended=time.time(), seconds=time.time() - began,
                                error_m=0.0, error_deg=0.0, off_p95=0.0, off_max=0.0, wall_min=out['follow']['wall_min'], driven=0.0, plan_length=None, last_15cm_s=None, zigzag=0.0, halts=0))
        if args.course in ('loop', 'box') and args.legs is None and sum(r['status'] != 'ok' for r in records) < 3:  # in a room 1.4 m wide: a box in the way for the whole leg, then a person who crosses in front
            def obstacle(name, goal, when, thing):
                gaps = []

                def watch():
                    if not world.things and when(world.pose):
                        world.things.append(thing())
                    if world.things:
                        moving = len(world.commands) and abs(world.commands[-1][1]) > .005
                        gaps.append((body_gap(world.pose, world.things[0].at(time.time()), world.things[0].r), bool(moving)))
                r = leg(goal, name, watch=watch)
                r.update(gap_min=min((g for g, _ in gaps), default=None), gap_min_driving=min((g for g, m in gaps if m), default=None))
                print(name, 'gap', r['gap_min'], 'while driving', r['gap_min_driving'], flush=True)
                world.things.clear()
                spin_until(lambda: False, 1.5)
            obstacle('box', BOX[1], lambda p: p[1] > .12, lambda: Obstacle((.12, .82)))
            obstacle('person', BOX[2], lambda p: p[1] < 1.28, lambda: Obstacle((-.45, .72), (.95, .72), r=.12, speed=.4))
        rate = (world.last[1] - world.first[1]) / (world.last[0] - world.first[0])
        log.flush()
        text = Path(log.name).read_text(errors='replace')
        import re
        out['old_scans'] = text.count('Robot to stop due to invalid source')
        rates = [float(b) for b in re.findall(r'Control loop missed its desired rate of [\d.]+ ?Hz.*?rate is ([\d.]+)', text)]
        moving = [r for r in records]
        cmd = np.array(world.commands)
        active = np.zeros(len(cmd), bool)
        for r in moving:
            active |= (cmd[:, 0] >= r['began']) & (cmd[:, 0] <= r['ended'])
        gaps = np.diff(cmd[active][:, 0])
        used = [r for r in records if r['goal'] not in ('box', 'person')]
        out.update(status='ok' if rate > .95 else f'invalid: real-time factor {rate:.3f}', real_time_factor=rate, records=records, control_misses=len(rates), control_rate_min=min(rates, default=None),
                   command_gap_p95=float(np.percentile(gaps[gaps < 1], 95)), reached=sum(r['status'] == 'ok' for r in used), goals=len(used) if args.legs else len(COURSES[args.course]),
                   seconds=sum(r['seconds'] for r in used), **({} if not used else dict(off_p95=float(np.mean([r['off_p95'] for r in used])), off_max=max(r['off_max'] for r in used),
                   wall_min=min(r['wall_min'] for r in used), zigzag=float(np.mean([r['zigzag'] for r in used])), last_15cm_s=float(np.mean([r['last_15cm_s'] or LIMIT for r in used])))),
                   monitor_s=sum(b[0] - a[0] for a, b in zip(monitor, monitor[1:]) if a[1] > 0), monitor_changes=len(monitor), finished=time.strftime('%F %T'))
        np.savez_compressed(f'{stem}.npz', estimates=np.array(estimates), track=np.array(world.track), commands=cmd, monitor=np.array(monitor).reshape(-1, 2), **{k: np.array(v) for k, v in raw.items()}, plan_times=[t for t, _ in plans], **{f'plan_{i}': p for i, (_, p) in enumerate(plans)}, smooth_times=[t for t, _ in smooth], **{f'smooth_{i}': p for i, (_, p) in enumerate(smooth)})
        Path(f'{stem}.json').write_text(json.dumps(out, indent=1))
        print({k: round(v, 3) if isinstance(v, float) else v for k, v in out.items() if k != 'records'}, flush=True)
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if args.pi and 'nav' in locals():
            nav.stdin.close()
            try:
                nav.wait(40)
            except subprocess.TimeoutExpired:
                nav.terminate()
            with open(f'{stem}.nav2.log', 'w') as f:
                subprocess.run([*pi, 'cat /tmp/mppi_test/nav2.log'], stdout=f, timeout=30)
        for proc in reversed(procs):
            for sig, wait in ((signal.SIGINT, 12), (signal.SIGTERM, 4), (signal.SIGKILL, 4)):
                try:
                    os.killpg(proc.pid, sig)
                    proc.wait(wait)
                    break
                except ProcessLookupError:
                    break
                except subprocess.TimeoutExpired:
                    pass
        shutil.rmtree(tmp, ignore_errors=True)


def main():
    if sys.argv[1:] == ['test']:
        return test()
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('variant')
    p.add_argument('seed', type=int)
    p.add_argument('--domain', type=int, required=True)
    p.add_argument('--cores')
    p.add_argument('--course', default='loop', choices=list(COURSES))
    p.add_argument('--arm', action='store_true', help='some beams slip through the folded arm and end behind the robot, as in the recording of 2026-12-24 16:51')
    p.add_argument('--thick', action='store_true', help='walls that fill the map cells, half a cell too far out')
    p.add_argument('--wheels', action='store_true', help='rotation from the wheels, 7-14 %% wrong, as before ros_ws')
    p.add_argument('--norear', action='store_true', help='without the filter for the directions behind the arm')
    p.add_argument('--follow', action='store_true', help='all goals at once to the waypoint_follower of Nav2')
    p.add_argument('--pi', action='store_true')
    p.add_argument('--film', action='store_true', help='a camera above the arena, see film.py; recordings before 2026-12-29 09:30 have every tenth plan, those named _plan every one')
    p.add_argument('--legs', type=int, help='only the first N goals, to look at something')
    args = p.parse_args()
    if args.domain not in DOMAINS:
        raise SystemExit('domains 80-95 only: 33, 67-70 and 78 are real robots')
    stem = str(HERE / 'out' / f'{args.variant}_{args.course}_{args.seed}') + '_arm' * args.arm + '_thick' * args.thick + '_wheels' * args.wheels + '_norear' * args.norear + '_follow' * args.follow + '_plan' * args.film + '_pi' * args.pi
    if os.path.exists(stem + '.json'):
        raise SystemExit(f'{stem}.json exists')
    import fcntl
    lock = open(f'/tmp/corner_lab_{args.domain}', 'w')
    fcntl.flock(lock, fcntl.LOCK_EX)  # a second drive on this domain waits
    code = 1
    try:
        drive(args, dict(variant=args.variant, course=args.course, seed=args.seed, pi=args.pi), stem)
        code = 0
    except Exception as error:
        traceback.print_exc()
        with open(HERE / 'out/failed.txt', 'a') as f:
            f.write(f'{time.strftime("%F %T")} {Path(stem).name} {str(error)[:90]}\n')
    finally:
        sys.stdout.flush()
        os._exit(code)


if __name__ == '__main__':
    main()
