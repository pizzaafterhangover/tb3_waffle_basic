"""World side of a run: simulate the arena, send the goals to Nav2 and score the drive against the true position.

usage: drive.py RUN [--seed N] [--course forward|reverse|box|boxes] [--idle SEC] [--fake]      (bench.py calls this)
       drive.py test        check the scoring, without any ROS traffic
Waits until stack.py says that RUN is ready, so the two start in any order, also on two machines (domain 90).
Writes results/RUN.drive.json and .drive.npz. Distances use the footprint of the real robot with its arm, which is wider
than the Gazebo model: a contact here can be one that Gazebo did not notice.
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time
import traceback
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parent
FOOTPRINT = (-0.205, -0.16, 0.125, 0.16)  # x0, y0, x1, y1 in base_link, as in nav2.yaml
BOX, AHEAD = 0.2, 0.8  # m: side of the box, and its distance in front of the robot
GOAL_LIMIT, TRIES = 90, 3
NARROW, SPREAD = (2, 5, 8, 11), 4.0  # goals whose way closes first when the heading is wrong (final/blocked.py); deg, how sure AMCL is, as in amcl/stage1.jsonl


def outline(boxes, step=0.005):
    """Points along the edges of the wall boxes, so a distance is at most 2.5 mm too large."""
    points = []
    for x0, y0, x1, y1 in boxes:
        x, y = (np.linspace(a, b, max(2, math.ceil((b - a) / step) + 1)) for a, b in ((x0, x1), (y0, y1)))
        points += [np.c_[x, 0 * x + y0], np.c_[x, 0 * x + y1], np.c_[0 * y + x0, y], np.c_[0 * y + x1, y]]
    return np.concatenate(points).astype(np.float32)


def clearance(track, points):
    """Distance from the footprint to the nearest point for every (t, x, y, yaw) of the track; 0 is a contact."""
    x0, y0, x1, y1 = FOOTPRINT
    out = []
    for part in np.array_split(track, max(1, len(track) // 200)):
        c, s = np.cos(part[:, 3:4]).astype(np.float32), np.sin(part[:, 3:4]).astype(np.float32)
        dx, dy = points[:, 0] - part[:, 1:2].astype(np.float32), points[:, 1] - part[:, 2:3].astype(np.float32)
        x, y = c * dx + s * dy, c * dy - s * dx
        out.append(np.hypot(np.maximum(0, np.maximum(x0 - x, x - x1)), np.maximum(0, np.maximum(y0 - y, y - y1))).min(1))
    return np.concatenate(out)


def off_path(track, plans):
    """Distance of every true position to the plan that was valid at that time."""
    out = []
    for i, (since, path) in enumerate(plans):
        until = plans[i + 1][0] if i + 1 < len(plans) else np.inf
        p = track[(track[:, 0] >= since) & (track[:, 0] < until), 1:3]
        if len(path) < 2 or not len(p):
            continue
        a, d = path[:-1], np.diff(path, axis=0)
        t = np.clip(((p[:, None] - a) * d).sum(2) / np.maximum(1e-12, (d ** 2).sum(1)), 0, 1)
        out.append(np.linalg.norm(p[:, None] - a - t[..., None] * d, axis=2).min(1))
    return np.concatenate(out) if out else np.array([])


def halts(track, active):
    """Times the robot stood still for a second or more, neither driving nor turning, while it had a goal."""
    count = 0
    for a, b in active:
        part = track[(track[:, 0] >= a) & (track[:, 0] <= b)][::5]  # 10 Hz
        if len(part) < 12:
            continue
        dt = np.diff(part[:, 0])
        still = (np.linalg.norm(np.diff(part[:, 1:3], axis=0), axis=1) / dt < 0.01) & (np.abs(np.diff(np.unwrap(part[:, 3]))) / dt < 0.05)
        edges = np.flatnonzero(np.diff(np.r_[0, still, 0]))
        count += int(((edges[1::2] - edges[::2]) >= 10).sum())
    return count


def course(name, start, loop):
    """Goals as (x, y, yaw); each one already faces the next, like the short segments the fleet manager sends."""
    if name == 'box':
        points = loop[:3]
    else:
        points = [loop[0], *(loop[1:] if name != 'reverse' else loop[:0:-1]), loop[0], start]
    yaws = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(points, points[1:])]
    return [(*p, y) for p, y in zip(points, [*yaws, yaws[-1]])]


def test():
    def same(a, b, tol=0.003):
        assert np.allclose(a, b, atol=tol), (a, b)
    wall = outline([(1.0, -1.0, 1.1, 1.0)])
    pose = lambda x, y, yaw: np.array([[0.0, x, y, yaw]])  # noqa: E731
    same(clearance(pose(0.5, 0, 0), wall), 0.375)            # front
    same(clearance(pose(0.5, 0, math.pi), wall), 0.295)      # rear
    same(clearance(pose(0.5, 0, math.pi / 2), wall), 0.34)   # side
    turn = math.radians(30)
    same(clearance(pose(0.5, 0, turn), wall), 0.5 - 0.125 * math.cos(turn) - 0.16 * math.sin(turn))  # a corner
    assert clearance(pose(0.9, 0, 0), wall)[0] == 0
    t = np.arange(0, 20, 0.02)
    track = np.c_[t, 0.1 * t, 0 * t + 0.03, 0 * t]
    plans = [(0.0, np.array([[0, 0], [1.0, 0]])), (10.0, np.array([[1.0, 0.05], [2.0, 0.05]]))]
    off = off_path(track, plans)
    same(off[:400], 0.03)
    same(off[600:], 0.02)
    standing = track.copy()
    standing[300:400, 1] = standing[300, 1]  # 2 s
    standing[400:, 1] -= standing[400, 1] - standing[300, 1]
    assert halts(track, [(0, 20)]) == 0 and halts(standing, [(0, 20)]) == 1 and halts(standing, [(10, 20)]) == 0
    turning = standing.copy()
    turning[300:400, 3] = np.linspace(0, 1, 100)
    assert halts(turning, [(0, 20)]) == 0
    square = [(1, 0), (1, 1), (0, 1), (0, 0)]
    assert [g[:2] for g in course('reverse', (2, 0), square)] == [(1, 0), (0, 0), (0, 1), (1, 1), (1, 0), (2, 0)]
    same([g[2] for g in course('forward', (2, 0), square)], [math.pi / 2, math.pi, -math.pi / 2, 0, 0, 0])
    print('ok')


def drive(args, out):
    wanted = {k: os.environ[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE')}
    sys.path.insert(0, str(ROOT.parent / 'carto_bench/gazebo'))
    from make_bag import LIDAR, LOOP, SHARE, START, Driver, robot_sdf, wall_boxes, world_sdf, yaw
    # Importing make_bag switches to its own domain and Gazebo partition, so set ours after it.
    os.environ.update(wanted, GZ_PARTITION=f'nav_bench_{wanted["ROS_DOMAIN_ID"]}', GZ_SIM_RESOURCE_PATH=os.path.dirname(SHARE))
    import rclpy
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, TwistStamped
    from nav2_msgs.action import ComputePathToPose, NavigateToPose
    from nav2_msgs.msg import CollisionMonitorState
    from nav_msgs.msg import Path as PathMsg
    from rclpy.action import ActionClient
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import Bool, String
    from tf2_ros import StaticTransformBroadcaster

    class World(Driver):  # its step() would send its own commands, so it is never called
        def __init__(self, node):
            self.track, self.sees_box = [], []
            super().__init__(node, 1, args.seed, 0.0, 0.0, 0.0)
            # make_bag puts the reflections of the arm 0.2 m behind the lidar, just outside the footprint, and Nav2 then
            # refuses to turn. In the recording of the real robot (real_1211_1142) they are all at 0.05-0.08 m.
            arm, self.self_hit = self.self_hit, np.zeros_like(self.self_hit)
            publish = self.scan.publish

            def as_driver(m):
                ranges = np.array(m.ranges)
                ranges[arm] = self.random.uniform(0.05, 0.08, arm.sum())
                m.ranges, m.range_min, m.range_max = ranges.tolist(), args.range_min, 3.5
                publish(m)
                if self.pose:
                    x, y, a = self.pose
                    dx, dy = (b - p - o for b, p, o in zip(box_at, (x, y), (LIDAR[0] * math.cos(a), LIDAR[0] * math.sin(a))))
                    beam = round((math.remainder(math.atan2(dy, dx) - a - m.angle_min, 2 * math.pi) % (2 * math.pi)) / m.angle_increment) % len(ranges)
                    self.sees_box.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, bool(m.range_min < ranges[beam] < math.hypot(dx, dy) + 0.05)))
            self.scan = SimpleNamespace(publish=as_driver)
            self.wheels = node.create_publisher(TwistStamped, '/cmd_vel_robot', 10)
            node.create_subscription(TwistStamped, '/cmd_vel', self.as_firmware, 10)

        def as_firmware(self, m):  # OpenCR takes whole steps of 0.01 m/s and 0.01 rad/s and cuts off the rest
            m.twist.linear.x, m.twist.angular.z = (math.trunc(round(v * 100, 6)) / 100 for v in (m.twist.linear.x, m.twist.angular.z))
            self.wheels.publish(m)

        def on_truth(self, m):
            super().on_truth(m)
            p = m.pose.pose
            self.track.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.position.x, p.position.y, yaw(p.orientation)))

    goals = course(args.course, START, LOOP)
    legs = {'box': [2], 'boxes': [2, 8]}.get(args.course, [])  # the goals behind a box; 8 lies in the southern passage, too narrow to pass a box
    places = {i: tuple(a + AHEAD * (b - a) / math.dist(LOOP[i - 1], LOOP[i]) for a, b in zip(LOOP[i - 1], LOOP[i])) for i in legs or [2]}
    box_at = places[legs[0] if legs else 2]
    tmp = tempfile.mkdtemp()
    log = open(ROOT / f'results/{args.run}.drive.log', 'w')
    procs = []

    def start(cmd):
        procs.append(subprocess.Popen(cmd, stdout=log, stderr=log, stdin=subprocess.DEVNULL, start_new_session=True))

    rclpy.init()
    node = rclpy.create_node('nav_drive')
    try:
        end = time.monotonic() + 3
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        others = [n for n in node.get_node_names() if n not in ('nav_drive', 'nav_stack') and not n.startswith('_')]
        if others:
            raise RuntimeError(f'other nodes are on this domain, stop them first: {others}')
        if args.fake:
            start([sys.executable, str(ROOT / 'fake_world.py'), *map(str, (*START, *box_at, LIDAR[0]))])
        else:
            Path(tmp, 'world.sdf').write_text(world_sdf())
            Path(tmp, 'robot.sdf').write_text(robot_sdf())
            size = f'<geometry><box><size>{BOX} {BOX} 0.3</size></box></geometry>'
            Path(tmp, 'box.sdf').write_text(
                '<?xml version="1.0"?><sdf version="1.8"><model name="box"><static>1</static><link name="link">'
                f'<collision name="c">{size}</collision><visual name="v">{size}</visual></link></model></sdf>')
            Path(tmp, 'bridge.yaml').write_text(''.join(
                f'- ros_topic_name: "/{r}"\n  gz_topic_name: "/{g}"\n  ros_type_name: "{rt}"\n  gz_type_name: "{gt}"\n  direction: {d}\n'
                for r, g, rt, gt, d in (
                    ('scan_raw', 'scan', 'sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan', 'GZ_TO_ROS'),
                    ('clock_raw', 'clock', 'rosgraph_msgs/msg/Clock', 'gz.msgs.Clock', 'GZ_TO_ROS'),
                    ('truth_odom', 'truth_odom', 'nav_msgs/msg/Odometry', 'gz.msgs.Odometry', 'GZ_TO_ROS'),
                    ('cmd_vel_robot', 'cmd_vel', 'geometry_msgs/msg/TwistStamped', 'gz.msgs.Twist', 'ROS_TO_GZ'))))
            start(['gz', 'sim', '-s', '-r', '--headless-rendering', f'{tmp}/world.sdf'])
            start(['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge', '--ros-args', '-p', f'config_file:={tmp}/bridge.yaml'])
            start(['ros2', 'run', 'ros_gz_sim', 'create', '-world', 'default', '-name', 'waffle', '-file', f'{tmp}/robot.sdf',
                   '-x', str(START[0]), '-y', str(START[1]), '-z', '0.01'])  # not run(): on a timeout that leaves the real process
            if procs[-1].wait(60):
                raise RuntimeError(f'the robot was not placed in Gazebo, see {log.name}')
        static, frames = StaticTransformBroadcaster(node), []
        for parent, child, xyz in (('base_footprint', 'base_link', (0., 0., .010)), ('base_link', 'imu_link', (0., 0., .068)),
                                   ('base_link', 'base_scan', LIDAR)):
            t = TransformStamped()
            t.header.frame_id, t.child_frame_id = parent, child
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
            t.transform.rotation.w = 1.0
            frames.append(t)
        static.sendTransform(frames)
        world, plans, monitor, ready = World(node), [], [], []
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(PathMsg, '/plan', lambda m: plans.append((world.last_clock, np.array(
            # Cartographer's map starts at the pose where the robot starts, not at the origin of the arena.
            [(p.pose.position.x + START[0], p.pose.position.y + START[1]) for p in m.poses]).reshape(-1, 2))), 10)
        node.create_subscription(CollisionMonitorState, '/collision_monitor_state', lambda m: monitor.append(m.action_type), 10)
        node.create_subscription(String, '/nav_bench/ready', lambda m: ready.append(m.data), latched)
        show_box = node.create_publisher(Bool, '/box', 10)
        new_pose = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        here = node.create_publisher(String, '/nav_bench/run', latched)
        client = ActionClient(node, NavigateToPose, 'navigate_to_pose')

        def spin_until(done, seconds, what=None):
            end = time.monotonic() + seconds
            while not done():
                if time.monotonic() > end:
                    if what:
                        raise RuntimeError(f'{what}, see {log.name}')
                    return False
                rclpy.spin_once(node, timeout_sec=0.05)
            return True

        def go(goal, watch=lambda: None, limit=GOAL_LIMIT):
            """Send one goal; (status, seconds of simulated time)."""
            msg = NavigateToPose.Goal()
            msg.pose.header.frame_id = 'map'
            msg.pose.pose.position.x, msg.pose.pose.position.y = goal[0] - START[0], goal[1] - START[1]
            msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(goal[2] / 2), math.cos(goal[2] / 2)
            began = world.last_clock
            sent = client.send_goal_async(msg)
            spin_until(sent.done, 10, 'Nav2 does not answer')
            if not sent.result().accepted:
                return 'rejected', 0.0
            result = sent.result().get_result_async()

            def done():
                watch()
                return result.done()
            if not spin_until(done, limit):
                spin_until(sent.result().cancel_goal_async().done, 5)
                status = 'timeout'
            else:
                reply = result.result()
                status = 'ok' if reply.status == GoalStatus.STATUS_SUCCEEDED else f'error {reply.result.error_code}'
            active.append((began, world.last_clock))
            return status, world.last_clock - began

        planner = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')

        def ask_path(goal, origin=None):
            """(milliseconds until the answer, length of the path) or None. Nav2's own planning_time follows the simulated clock."""
            msg = ComputePathToPose.Goal(planner_id='GridBased', use_start=origin is not None)
            for pose, (x, y) in ((msg.start, origin or goal[:2]), (msg.goal, goal[:2])):
                pose.header.frame_id, pose.pose.orientation.w = 'map', 1.0
                pose.pose.position.x, pose.pose.position.y = x - START[0], y - START[1]
            began = time.monotonic()
            sent = planner.send_goal_async(msg)
            if not spin_until(sent.done, 5) or not sent.result().accepted:
                return None
            result = sent.result().get_result_async()
            if not spin_until(result.done, 5) or result.result().status != GoalStatus.STATUS_SUCCEEDED:
                return None
            took = 1e3 * (time.monotonic() - began)
            points = np.array([(p.pose.position.x, p.pose.position.y) for p in result.result().result.path.poses])
            return took, float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())

        def blink(goal):
            """(box out of the scan, first short path after it) for every time the box is taken away. The goal course waits for neither."""
            out = []

            def detours():
                path = ask_path(goal)
                return path is None or path[1] > 1.5 * math.dist(world.pose[:2], goal[:2])
            for i in range(args.blink):
                if i:
                    put_box(True)
                    spin_until(lambda: world.sees_box[-1][1] and detours(), 20, 'the box did not come back')
                spin_until(lambda: False, 0.5 + 1.2 * float(world.random.uniform()))  # another moment of the map's own period
                gone = put_box(False)
                spin_until(lambda: not world.sees_box[-1][1] and world.sees_box[-1][0] > gone, 20, 'the box did not go')
                unseen = next(t for t, hit in world.sees_box if t > gone and not hit)
                asked = [world.last_clock]

                def short():
                    asked[0] = world.last_clock
                    return not detours()
                out.append((gone, unseen, asked[0] if spin_until(short, 10) else None))
            return out

        def kick(degrees):
            """Give AMCL the true place with a wrong heading, as if it had slipped there by itself."""
            x, y, a = world.pose
            m = PoseWithCovarianceStamped()
            m.header.frame_id = 'map'
            m.pose.pose.position.x, m.pose.pose.position.y = x - START[0], y - START[1]
            a += math.radians(degrees)
            m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
            m.pose.covariance[0] = m.pose.covariance[7] = 0.03 ** 2
            m.pose.covariance[35] = math.radians(SPREAD) ** 2
            new_pose.publish(m)
            spin_until(lambda: False, 1.5)  # the global map is drawn once a second

        def put_box(there, i=2):
            name, box_at = 'box' if i == 2 else f'box{i}', places[i]
            show_box.publish(Bool(data=there))
            if not args.fake:
                start(['ros2', 'run', 'ros_gz_sim', 'create', '-world', 'default', '-name', name, '-file', f'{tmp}/box.sdf',
                       '-x', str(box_at[0]), '-y', str(box_at[1]), '-z', '0.15'] if there else
                      ['gz', 'service', '-s', '/world/default/remove', '--reqtype', 'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean',
                       '--timeout', '5000', '--req', f'name: "{name}", type: MODEL'])
            return world.last_clock

        spin_until(lambda: world.pose and world.scans >= 20, 25, 'no pose or scan from the simulator')
        print('sensors run, waiting for stack.py', flush=True)
        here.publish(String(data=args.run))
        ticked = [world.last_clock, time.monotonic()]

        def clock_runs():  # the clock sometimes stops while laser and pose go on, and then Nav2 waits for good
            if world.last_clock != ticked[0]:
                ticked[:] = world.last_clock, time.monotonic()
            if time.monotonic() - ticked[1] > 8:
                raise RuntimeError('the clock of the simulator stopped')
        spin_until(lambda: clock_runs() or args.run in ready, args.wait, 'stack.py did not become ready')
        spin_until(client.server_is_ready, 20, 'no navigate_to_pose server')
        spin_until(lambda: False, args.idle)
        active, records, box, boxes = [], [], {}, []
        limit = 240 if args.course == 'boxes' else GOAL_LIMIT  # the way around the arena takes longer than 90 s
        if args.stay:
            boxes.append({'goal': legs.pop(), 'shown': put_box(True, 8), 'gone': None})
            spin_until(lambda: False, 3)
        real0, sim0 = time.monotonic(), world.last_clock
        for i, goal in enumerate(goals):
            if i in legs:
                origin, shown = world.pose, []

                removed = []

                def appear():
                    if not shown and math.dist(world.pose[:2], origin[:2]) > 0.05:
                        shown.append(put_box(True, i))
                    if args.hold and shown and not removed and world.last_clock > shown[0] + args.hold:
                        removed.append(put_box(False, i))
                status, seconds = go(goal, appear, 240 if args.hold else GOAL_LIMIT)
                if args.hold:
                    arrived, spent = status, seconds
                    spin_until(lambda: appear() or bool(removed), args.hold + 5, 'the box was not taken away')
                spin_until(lambda: False, 2)
                gone = removed[0] if removed else put_box(False, i) if not args.blink else world.last_clock
                box = {'shown': shown[0] if shown else None, 'gone': gone, 'result': status, 'forgotten_s': None}
                if args.blink:
                    box['blinks'] = blink(goal)
                if args.hold:
                    box.update(alone=arrived, alone_s=spent, alone_error_m=math.dist(world.pose[:2], goal[:2]))
                boxes.append({'goal': i, **box})
                spin_until(lambda: False, args.push_wait)
                while not args.push and not args.blink and not args.hold and world.last_clock < gone + 180:  # until the maps forget the box, Nav2 drives 5 m around or squeezes past
                    spin_until(lambda: False, 1)
                    path = ask_path(goal)
                    if path and path[1] < 1.05 * math.dist(world.pose[:2], goal[:2]):
                        box['forgotten_s'] = world.last_clock - gone
                        break
            if args.kick and i in NARROW:
                kick(args.kick if NARROW.index(i) % 2 else -args.kick)
            for attempt in range(1, (90 if args.push and box else TRIES) + 1):
                status, seconds = go(goal, limit=limit)
                x, y, a = world.pose
                records.append({'goal': i, 'attempt': attempt, 'status': status, 'seconds': seconds,
                                'error_m': math.dist((x, y), goal[:2]),
                                'error_deg': abs(math.degrees(math.remainder(a - goal[2], 2 * math.pi)))})
                print(records[-1], flush=True)
                if status == 'ok' or args.push and box and world.last_clock > box['gone'] + 180:
                    break
                spin_until(lambda: False, 2)
            world.new_floor()  # another wheel error for the next leg
            if status != 'ok':
                break
        rate = (world.last_clock - sim0) / (time.monotonic() - real0)

        answers = [a[0] for a in (ask_path(LOOP[6], LOOP[0]) for _ in range(10)) if a]  # across the arena, the longest search

        track = np.array(world.track)
        moving = np.zeros(len(track), bool)
        for a, b in active:
            moving |= (track[:, 0] >= a) & (track[:, 0] <= b)
        used = track[moving][::2]  # 25 Hz: 5 mm of driving, 1 degree of turning
        free = clearance(used, outline(wall_boxes()))
        off = off_path(used, plans)
        good = [r for r in records if r['status'] == 'ok']
        problems = ([f'real-time factor {rate:.3f}'] if rate < 0.95 else [])
        out.update(
            status='invalid: ' + '; '.join(problems) if problems else 'ok', real_time_factor=rate,
            goals=len(goals), goals_reached=len(good), goals_first_try=sum(r['attempt'] == 1 for r in good), records=records,
            drive_s=active[-1][1] - active[0][0], off_path_p95_m=float(np.percentile(off, 95)) if len(off) else None,
            off_path_max_m=float(off.max()) if len(off) else None,
            goal_error_max_m=max((r['error_m'] for r in good), default=None), goal_error_max_deg=max((r['error_deg'] for r in good), default=None),
            wall_min_m=float(free.min()), wall_min_at=[round(float(v), 3) for v in used[free.argmin()]], contact=bool((free == 0).any()),
            halts=halts(track, active), monitor_actions=int((np.diff(np.r_[0, np.array(monitor) > 0]) == 1).sum()),
            path_answer_ms_max=max(answers, default=None), path_answer_ms_median=float(np.median(answers)) if answers else None,
            finished=time.strftime('%Y-%m-%d %H:%M:%S'))
        for b in boxes:
            near = track[(track[:, 0] >= (b['shown'] or np.inf)) & (track[:, 0] <= (b['gone'] or np.inf))]
            (x, y), half = places[b['goal']], BOX / 2
            gap = clearance(near, outline([(x - half, y - half, x + half, y + half)])) if len(near) else []
            b.update(gap_at_appearance_m=float(gap[0]) if len(gap) else None, gap_min_m=float(gap.min()) if len(gap) else None)
        if args.course == 'boxes':
            out['boxes'] = boxes
        elif boxes:
            out['box'] = boxes[0]
        np.savez_compressed(ROOT / f'results/{args.run}.drive.npz', track=track, plan_times=[t for t, _ in plans],
                            **{f'plan_{i}': p for i, (_, p) in enumerate(plans)})
        (ROOT / f'results/{args.run}.drive.json').write_text(json.dumps(out, indent=1))
        print(json.dumps({k: out.get(k) for k in ('status', 'goals', 'goals_first_try', 'drive_s', 'off_path_p95_m', 'wall_min_m',
                                                  'contact', 'halts', 'monitor_actions', 'path_answer_ms_median', 'box', 'boxes')}))
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # a second Ctrl-C would leave nodes behind
        for proc in reversed(procs):
            for sig in (signal.SIGINT, signal.SIGKILL):
                try:
                    os.killpg(proc.pid, sig)
                    proc.wait(5)
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    pass


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('run')
    p.add_argument('--seed', type=int, default=21)
    p.add_argument('--course', choices=['forward', 'reverse', 'box', 'boxes'], default='forward')
    p.add_argument('--idle', type=float, default=0, help='seconds to stand still before the first goal')
    p.add_argument('--wait', type=float, default=180, help='seconds until stack.py must be ready')
    p.add_argument('--range-min', type=float, default=0.12, help="the lidar driver's; with the old 0.05 the collision monitor "
                   'takes the arm for an obstacle and stops every command')
    p.add_argument('--push', action='store_true', help='box course: send the goal again at once and every 2 s for up to 180 s, as a fleet manager does, instead of waiting for a free path')
    p.add_argument('--blink', type=int, default=0, help='box course: after the stop, take the box away and put it back N times, and time how long the global map still plans around it')
    p.add_argument('--push-wait', type=float, default=0, help='with --push: seconds between taking the box away and the next goal')
    p.add_argument('--hold', type=float, default=0, help='box course: take the box away N s after it appeared while the goal is still active; does Nav2 get there by itself?')
    p.add_argument('--stay', action='store_true', help='boxes course: the second box stands there from the start and is never taken away')
    p.add_argument('--kick', type=float, default=0, help='forward course: turn the pose of AMCL by N degrees before the four narrow legs')
    p.add_argument('--fake', action='store_true', help='fake_world.py instead of Gazebo, only to test the tools')
    args = p.parse_args()
    if args.run == 'test':
        return test()
    if os.environ.get('ROS_DOMAIN_ID') not in ('90', '92', '93', '94', '95', '85', '86', '87', '88', '89', '96'):
        raise SystemExit(f"ROS_DOMAIN_ID is {os.environ.get('ROS_DOMAIN_ID')}, only 85 to 90 and 92 to 96 are for tests")
    if (ROOT / f'results/{args.run}.drive.json').exists():
        raise SystemExit(f'{args.run} already exists')
    out = {'run': args.run, 'course': args.course, 'seed': args.seed, 'range_min': args.range_min, 'world': 'fake' if args.fake else 'gazebo'}
    code = 1
    try:
        drive(args, out)
        code = 0
    except Exception as error:
        failed = ROOT / f'results/{args.run}.drive.failed{int(time.time())}.json'
        failed.write_text(json.dumps({**out, 'status': f'failed: {error}', 'finished': time.strftime('%Y-%m-%d %H:%M:%S')}, indent=1))
        traceback.print_exc()
        log = ROOT / f'results/{args.run}.drive.log'
        if log.exists():  # the next attempt overwrites it
            failed.with_suffix('.log').write_bytes(log.read_bytes())
    finally:  # closing ROS the normal way can hang, see stack.py
        sys.stdout.flush()
        os._exit(code)


if __name__ == '__main__':
    main()
