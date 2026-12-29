"""The recording of the real robot (carto_bench/bags/real_1211_1142, the 104 s before its wheel data stop) for several AMCL settings.

usage: real.py OUT.jsonl        ROS_DOMAIN_ID 90, LOCALHOST
The true pose is unknown. The heading at which the scan fits the map best (searched around the pose of AMCL) stands in for it.
The map was made from the same recording, so this shows which setting follows the walls better, not how exact it is.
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
from scipy.ndimage import distance_transform_edt

from replay import ROOT, yaw

CARTO = ROOT.parent / 'carto_bench'
BAG, MAP = CARTO / 'bags/real_1211_1142', CARTO / 'final/map/arena_real_1211.yaml'
TRACK = CARTO / 'results/T3a05_S30_W10_R025_real_1211_1142_docker_r5.tf.npz'
SECONDS, RATE = 104, 4
PROB = {'laser_model_type': 'likelihood_field_prob'}
SETTINGS = {'base_1': {}, 'base_2': {}, 'base_3': {}, 'prob_1': PROB, 'prob_2': PROB, 'prob_3': PROB}


def read():
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(BAG), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    odom, scans = [], []
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        if topic == '/odom':
            m = deserialize_message(raw, Odometry)
            odom.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation)))
        elif topic == '/scan':
            m = deserialize_message(raw, LaserScan)
            r, a = np.array(m.ranges), m.angle_min + m.angle_increment * np.arange(len(m.ranges))
            ok = np.isfinite(r) & (r > 0.15) & (r < 3.5)
            scans.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])))
    return np.array(sorted(odom)), scans


def compose(a, b):
    """Pose b given in the frame a, both arrays of (x, y, yaw) rows."""
    c, s = np.cos(a[..., 2]), np.sin(a[..., 2])
    return np.stack([a[..., 0] + c * b[..., 0] - s * b[..., 1], a[..., 1] + s * b[..., 0] + c * b[..., 1], a[..., 2] + b[..., 2]], -1)


def field():
    info = yaml.safe_load(MAP.read_text())
    from PIL import Image
    grid = np.array(Image.open(MAP.with_name(info['image'])))[::-1]
    return distance_transform_edt(grid > 255 * (1 - info['occupied_thresh'])) * info['resolution'], info


def misfit(pose, px, py, dist, info):
    """Mean distance from a scan point to the nearest wall of the map, m; points far from any wall count as 0.2 m."""
    laser = compose(pose, np.array([-0.024, 0, 0]))
    c, s = math.cos(laser[2]), math.sin(laser[2])
    i = ((laser[1] + s * px + c * py - info['origin'][1]) / info['resolution']).astype(int)
    j = ((laser[0] + c * px - s * py - info['origin'][0]) / info['resolution']).astype(int)
    ok = (i >= 0) & (j >= 0) & (i < dist.shape[0]) & (j < dist.shape[1])
    d = np.full(len(px), 0.2)
    d[ok] = np.minimum(dist[i[ok], j[ok]], 0.2)
    return d.mean()


def best_heading(pose, px, py, dist, info):
    """Heading error of a pose against the map, deg: the turn (with up to 6 cm of shift) at which the scan fits best."""
    turns = np.radians(np.arange(-15, 15.1, 1))
    options = [(misfit(pose + np.array([dx, dy, t]), px, py, dist, info), t) for t in turns for dx in (-0.06, -0.03, 0, 0.03, 0.06) for dy in (-0.06, -0.03, 0, 0.03, 0.06)]
    return -math.degrees(min(options)[1])


def run(start_pose):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from lifecycle_msgs.srv import ChangeState, GetState
    node, procs, poses, folder = rclpy.create_node('amcl_real'), [], {k: [] for k in SETTINGS}, tempfile.mkdtemp()
    for k in SETTINGS:
        node.create_subscription(PoseWithCovarianceStamped, f'/{k}/pose', lambda m, k=k: poses[k].append(
            (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation))), 100)
    base = yaml.safe_load((ROOT / 'configs/A3.yaml').read_text())['amcl']['ros__parameters']
    del base['saved_pose_filepath']
    start = lambda cmd: procs.append(subprocess.Popen(cmd, start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))  # noqa: E731
    try:
        start(['ros2', 'run', 'nav2_map_server', 'map_server', '--ros-args', '-p', 'use_sim_time:=true', '-p', f'yaml_filename:={MAP}'])
        for k, change in SETTINGS.items():
            values = {**base, **change, 'tf_broadcast': False, 'use_sim_time': True, 'set_initial_pose': True, 'initial_pose': dict(zip(('x', 'y', 'yaw'), map(float, start_pose)), z=0.0)}
            Path(f'{folder}/{k}.yaml').write_text(yaml.safe_dump({'/**': {'ros__parameters': values}}))
            start(['/opt/ros/lyrical/lib/nav2_amcl/amcl', '--ros-args', '-r', f'__node:={k}', '-r', f'amcl_pose:=/{k}/pose', '-r', f'particle_cloud:=/{k}/cloud', '--params-file', f'{folder}/{k}.yaml'])
        for k in ('map_server', *SETTINGS):
            change, get, end, state = node.create_client(ChangeState, f'/{k}/change_state'), node.create_client(GetState, f'/{k}/get_state'), time.monotonic() + 40, 0
            while state != 3:
                assert time.monotonic() < end, f'{k} is not active'
                for client, request in ((get, GetState.Request()), (change, None)):
                    if request is None:
                        if state not in (1, 2):
                            continue
                        request = ChangeState.Request()
                        request.transition.id = 1 if state == 1 else 3
                    if client.wait_for_service(0.5):
                        reply = client.call_async(request)
                        rclpy.spin_until_future_complete(node, reply, timeout_sec=3)
                        if client is get and reply.done():
                            state = reply.result().current_state.id
        play = subprocess.Popen(['ros2', 'bag', 'play', str(BAG), '--clock', '100', '--playback-duration', str(SECONDS), '--rate', str(RATE), '--topics', '/scan', '/tf', '/tf_static', '/odom',
                                 '--disable-keyboard-controls'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        while play.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        for p in procs:
            for sig in (signal.SIGINT, signal.SIGKILL):
                try:
                    os.killpg(p.pid, sig)
                    p.wait(1)
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    pass
    return poses


def interp(t, rows):
    return np.stack([np.interp(t, rows[:, 0], np.unwrap(rows[:, k]) if k == 3 else rows[:, k]) for k in (1, 2, 3)], -1)


if __name__ == '__main__':
    assert os.environ.get('ROS_DOMAIN_ID') == '90' and os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
    import rclpy
    rclpy.init()
    odom, scans = read()
    begin = odom[0, 0]
    odom = odom[odom[:, 0] < begin + SECONDS]
    correction = np.load(TRACK)['tf']
    carto = lambda t: interp(t, correction)  # noqa: E731, map -> base_footprint
    dist, info = field()
    sample = [s for s in scans if begin + 3 < s[0] < odom[-1, 0]][::10]
    times = np.array([s[0] for s in sample])
    path = np.hypot(*np.diff(odom[:, 1:3], axis=0).T).sum()
    print('%d scans compared, %.1f m driven, %.0f deg turned' % (len(sample), path, np.degrees(np.abs(np.diff(np.unwrap(odom[:, 3]))).sum())))
    for k, rows in run(carto(np.array([begin + 0.1]))[0]).items():
        p = np.array(sorted(rows))
        if len(p) < 3:
            print(k, 'gave', len(p), 'poses')
            continue
        at = compose(np.c_[np.zeros((len(p), 2)), np.zeros(len(p))], interp(p[:, 0], odom))
        i = np.maximum(0, np.searchsorted(p[:, 0], times, side='right') - 1)
        turn = p[i, 3] - at[i, 2]
        now = interp(times, odom)
        dx, dy = now[:, 0] - at[i, 0], now[:, 1] - at[i, 1]
        pose = np.c_[p[i, 1] + np.cos(turn) * dx - np.sin(turn) * dy, p[i, 2] + np.sin(turn) * dx + np.cos(turn) * dy, turn + now[:, 2]]
        fits = [best_heading(q, s[1], s[2], dist, info) for q, s in zip(pose, sample)]
        line = {'setting': k, 'poses': len(p), 'heading_vs_fit_mean': np.mean(np.abs(fits)), 'heading_vs_fit_95': np.percentile(np.abs(fits), 95), 'heading_vs_fit_max': np.max(np.abs(fits)),
                'scan_to_wall_cm': 100 * np.mean([misfit(q, s[1], s[2], dist, info) for q, s in zip(pose, sample)])}
        line = {a: round(float(b), 2) if a != 'setting' else b for a, b in line.items()}
        print(line, flush=True)
        with open(sys.argv[1], 'a') as f:
            f.write(json.dumps(line) + '\n')
    os._exit(0)
