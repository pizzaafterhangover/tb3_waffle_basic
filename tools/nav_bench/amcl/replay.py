"""Replay recorded drives for many AMCL settings at once and compare the pose that Nav2 would use with the true one.

usage: replay.py SETTINGS.json OUT.jsonl RUN [RUN ...]        ROS_DOMAIN_ID 92-95, LOCALHOST
SETTINGS: {name: {AMCL parameter: value, ..., "refresh": n}}; refresh asks AMCL for n updates without motion at the start of every leg.
One line per run and setting: the heading and position error at the start of every leg (when Nav2 plans) and over the whole drive.
runs.json says where a drive is in the recordings.
"""
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
RATE, START = float(os.environ.get('RATE', 4)), (0.26, 2.44)


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def yaw(q):
    return 2 * math.atan2(q.z, q.w)


def score(poses, odom, track, legs):
    """Errors of map->odom->base at every odometry sample: AMCL's last answer carried on by the wheels."""
    p, o = np.array(sorted(poses)), np.array(sorted(odom))
    o = o[(o[:, 0] >= max(track[0, 0], p[0, 0])) & (o[:, 0] <= track[-1, 0])]
    o[:, 3] = np.unwrap(o[:, 3])
    at = np.c_[[np.interp(p[:, 0], o[:, 0], o[:, k]) for k in (1, 2, 3)]].T
    i = np.searchsorted(p[:, 0], o[:, 0], side='right') - 1
    turn = p[i, 3] - at[i, 2]
    dx, dy = o[:, 1] - at[i, 0], o[:, 2] - at[i, 1]
    x, y = p[i, 1] + np.cos(turn) * dx - np.sin(turn) * dy, p[i, 2] + np.sin(turn) * dx + np.cos(turn) * dy
    true = [np.interp(o[:, 0], track[:, 0], track[:, k]) for k in (1, 2)] + [np.interp(o[:, 0], track[:, 0], np.unwrap(track[:, 3]))]
    place = 100 * np.hypot(x + START[0] - true[0], y + START[1] - true[1])
    head = np.degrees(wrap(turn + o[:, 3] - true[2]))
    k = [min(np.searchsorted(o[:, 0], t), len(o) - 1) for t in legs]
    return head, place, head[k], place[k], p[np.maximum(0, np.searchsorted(p[:, 0], legs) - 1), 4]


def replay(run, settings):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
    from lifecycle_msgs.srv import ChangeState, GetState
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from std_srvs.srv import Empty
    from tf2_ros import StaticTransformBroadcaster
    where, folder = json.loads((ROOT / 'amcl/runs.json').read_text())[run], tempfile.mkdtemp()
    data = np.load(ROOT / f'{run}.drive.npz')
    track, legs = data['track'], data['plan_times'][:14]
    base = yaml.safe_load((ROOT / 'configs/A3.yaml').read_text())['amcl']['ros__parameters']
    del base['saved_pose_filepath']
    node, procs, poses, odom, now = rclpy.create_node('amcl_replay'), [], {k: [] for k in settings}, [], [0.0]
    stamp = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9  # noqa: E731
    for k in settings:
        node.create_subscription(PoseWithCovarianceStamped, f'/{k}/pose', lambda m, k=k: poses[k].append(
            (stamp(m.header), m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation), math.degrees(math.sqrt(max(0, m.pose.covariance[35]))))), 100)
    node.create_subscription(Odometry, '/odom', lambda m: odom.append((stamp(m.header), m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation))), 200)
    node.create_subscription(Clock, '/clock', lambda m: now.__setitem__(0, m.clock.sec + m.clock.nanosec * 1e-9), 10)
    frame = TransformStamped()
    frame.header.frame_id, frame.child_frame_id = 'base_footprint', 'base_scan'
    frame.transform.translation.x, frame.transform.translation.z, frame.transform.rotation.w = -0.024, 0.132, 1.0
    static = StaticTransformBroadcaster(node)
    static.sendTransform([frame])

    def start(cmd):
        procs.append(subprocess.Popen(cmd, start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
        return procs[-1]

    def ask(client, request, limit=2.0):
        if not client.service_is_ready():
            return None
        reply, end = client.call_async(request), time.monotonic() + limit
        while not reply.done() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
        return reply.result() if reply.done() else None
    try:
        start(['ros2', 'run', 'nav2_map_server', 'map_server', '--ros-args', '-p', 'use_sim_time:=true', '-p', f'yaml_filename:={ROOT}/configs/arena.map.yaml'])
        for k, change in settings.items():
            file = f'{folder}/{k}.yaml'
            values = {**base, **{n: v for n, v in change.items() if n != 'refresh'}, 'tf_broadcast': False, 'use_sim_time': True}
            assert set(values) - set(base) <= {'use_sim_time'}, f'{k}: unknown parameter'
            Path(file).write_text(yaml.safe_dump({'/**': {'ros__parameters': values}}))
            start(['/opt/ros/lyrical/lib/nav2_amcl/amcl', '--ros-args', '-r', f'__node:={k}', '-r', f'amcl_pose:=/{k}/pose', '-r', f'particle_cloud:=/{k}/cloud',
                   '-r', f'request_nomotion_update:=/{k}/refresh', '-r', f'initialpose:=/{k}/initialpose', '--params-file', file])
        clients = {k: (node.create_client(ChangeState, f'/{k}/change_state'), node.create_client(GetState, f'/{k}/get_state')) for k in ('map_server', *settings)}
        refresh = {k: node.create_client(Empty, f'/{k}/refresh') for k, v in settings.items() if v.get('refresh')}
        left, end = list(clients), time.monotonic() + 60
        while left and time.monotonic() < end:
            for k in list(left):
                reply = ask(clients[k][1], GetState.Request())
                state = reply.current_state.id if reply else 0
                if state == 3:
                    left.remove(k)
                elif state in (1, 2):
                    request = ChangeState.Request()
                    request.transition.id = 1 if state == 1 else 3
                    ask(clients[k][0], request, 5)
            rclpy.spin_once(node, timeout_sec=0.05)
        assert not left, f'not active: {left}'
        play = start(['ros2', 'bag', 'play', str(ROOT / where['bag']), '--start-offset', str(where['offset']), '--playback-duration', str(where['sim1'] - where['sim0'] + 1),
                      '--rate', str(RATE), '--topics', '/scan', '/odom', '/tf', '/clock', '--disable-keyboard-controls'])
        due = [(t + 0.12 * j, k) for k in refresh for t in legs for j in range(settings[k]['refresh'])]
        due.sort()
        while play.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.02)
            while due and 0 < due[0][0] <= now[0]:
                refresh[due.pop(0)[1]].call_async(Empty.Request())
    finally:
        for p in procs:
            for sig in (signal.SIGINT, signal.SIGKILL):
                try:
                    os.killpg(p.pid, sig)
                    p.wait(0.5)
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    pass
        node.destroy_node()
    for k in settings:
        head, place, leg_head, leg_place, spread = score(poses[k], odom, track, legs)
        yield {'run': run, 'setting': k, 'updates': len(poses[k]), 'leg_heading_deg': leg_head.round(2).tolist(), 'leg_place_cm': leg_place.round(1).tolist(),
               'leg_spread_deg': spread.round(1).tolist(), 'heading_mean': round(float(np.abs(head).mean()), 2), 'heading_max': round(float(np.abs(head).max()), 1),
               'place_mean': round(float(place.mean()), 2), 'place_max': round(float(place.max()), 1)}


if __name__ == '__main__':
    assert os.environ.get('ROS_DOMAIN_ID') in ('90', '94', '95', '96') and os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
    import rclpy
    rclpy.init()
    todo, out = json.loads(Path(sys.argv[1]).read_text()), sys.argv[2]
    for name in sys.argv[3:]:
        for line in replay(name, todo):
            with open(out, 'a') as f:
                f.write(json.dumps(line) + '\n')
        print(time.strftime('%H:%M:%S'), name, flush=True)
    sys.stdout.flush()
    os._exit(0)
