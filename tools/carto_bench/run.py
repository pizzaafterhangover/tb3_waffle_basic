"""Replay a bag through Cartographer at 1x and write CPU, memory, latency, ATE, RPE and the map to OUT.json/.pgm.

usage: run.py CONFIG.lua BAG OUT.json [--duration SEC] [--grid-period SEC] [--map-resolution M]
Runs the same way in the Docker image and on the Pi. Use an otherwise empty ROS domain.
"""
import argparse
import csv
import glob
import hashlib
import json
import math
import os
import platform
import signal
import socket
import subprocess
import time

import numpy as np
import rclpy
import rosbag2_py
from ament_index_python.packages import get_package_prefix
from cartographer_ros_msgs.srv import ReadMetrics, TrajectoryQuery
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage

OVERRIDES = '-- overrides'  # sweep.py writes the changed parameters after this line
TRUTH_TOPICS = ['/ground_truth', '/isaac/base_pose']
TICK = os.sysconf('SC_CLK_TCK')
PREFIX = 'mapping_2d_'
GAUGES = {
    # 'local_trajectory_builder_latency' is the interval between results, not processing time, so it is not used.
    'cpu_real_time_ratio': PREFIX + 'local_trajectory_builder_cpu_real_time_ratio',
    'work_queue_delay_s': PREFIX + 'pose_graph_work_queue_delay',
    'work_queue_size': PREFIX + 'pose_graph_work_queue_size',
}


def cpu_seconds(pid):
    fields = open(f'/proc/{pid}/stat').read().rsplit(')', 1)[1].split()
    return (int(fields[11]) + int(fields[12])) / TICK


def memory_mb(pid, key):
    for line in open(f'/proc/{pid}/status'):
        if line.startswith(key + ':'):
            return int(line.split()[1]) / 1024


def read_int(path):
    try:
        return int(open(path).read())
    except OSError:
        return None


def machine_cpu():
    """(busy, total) CPU seconds summed over all cores of the machine."""
    v = [int(x) for x in open('/proc/stat').readline().split()[1:9]]
    return (sum(v) - v[3] - v[4]) / TICK, sum(v) / TICK


def scans_matched(families):
    """Every scan-match observes one residual, so the histogram total counts the scans actually processed."""
    for m in families.get(PREFIX + 'local_trajectory_builder_residuals', []):
        if any(label.key == 'component' and label.value == 'distance' for label in m.labels):
            return int(sum(b.count for b in m.counts_by_bucket))
    return 0


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def read_truth(bag):
    """Ground-truth base poses, the base->imu_link offset Cartographer tracks, and scan times since bag start."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[*TRUTH_TOPICS, '/tf_static', '/scan']))
    start = reader.get_metadata().starting_time.nanoseconds
    truth, offset, scans = [], None, []
    while reader.has_next():
        topic, data, received = reader.read_next()
        if topic == '/scan':
            scans.append((received - start) / 1e9)
        elif topic == '/tf_static':
            for t in deserialize_message(data, TFMessage).transforms:
                if t.child_frame_id == 'imu_link':
                    offset = (t.transform.translation.x, t.transform.translation.y)
        else:
            m = deserialize_message(data, PoseStamped)
            truth.append((stamp(m.header), m.pose.position.x, m.pose.position.y, yaw(m.pose.orientation)))
    has_clock = any(t.name == '/clock' for t in reader.get_all_topics_and_types())
    return np.array(truth), offset, np.array(scans), has_clock


def accuracy(estimate, truth, offset, step=1.0):
    """ATE after the best rigid 2D alignment, and RPE over every `step` metres driven (scan-matching drift)."""
    if not len(estimate):
        raise RuntimeError('cartographer produced no trajectory')
    estimate = estimate[(estimate[:, 0] >= truth[0, 0]) & (estimate[:, 0] <= truth[-1, 0])]
    t = estimate[:, 0]
    x, y = (np.interp(t, truth[:, 0], truth[:, i]) for i in (1, 2))
    a = np.interp(t, truth[:, 0], np.unwrap(truth[:, 3]))
    ref = np.c_[x + np.cos(a) * offset[0] - np.sin(a) * offset[1], y + np.sin(a) * offset[0] + np.cos(a) * offset[1]]
    est, b = estimate[:, 1:3], estimate[:, 3]
    ec, rc = est - est.mean(0), ref - ref.mean(0)
    angle = math.atan2((ec[:, 0] * rc[:, 1] - ec[:, 1] * rc[:, 0]).sum(), (ec * rc).sum())
    c, s = math.cos(angle), math.sin(angle)
    err = np.linalg.norm(ec @ np.array([[c, s], [-s, c]]) - rc, axis=1)

    driven = np.r_[0, np.cumsum(np.linalg.norm(np.diff(ref, axis=0), axis=1))]
    i = np.flatnonzero(driven + step <= driven[-1])
    j = np.searchsorted(driven, driven[i] + step)

    def relative(p, h):
        d = p[j] - p[i]
        return np.c_[np.cos(h[i]) * d[:, 0] + np.sin(h[i]) * d[:, 1], -np.sin(h[i]) * d[:, 0] + np.cos(h[i]) * d[:, 1]]
    out = {'ate_rmse_m': float(np.sqrt((err ** 2).mean())), 'ate_max_m': float(err.max()), 'nodes': len(err)}
    if len(i):
        move = np.linalg.norm(relative(est, b) - relative(ref, a), axis=1)
        turn = (b[j] - b[i]) - (a[j] - a[i])
        turn = np.degrees(np.arctan2(np.sin(turn), np.cos(turn)))
        out.update(rpe_1m_m=float(np.sqrt((move ** 2).mean())), rpe_1m_deg=float(np.sqrt((turn ** 2).mean())))
    return out


def save_map(grid, path):
    cells = np.array(grid.data, dtype=np.int16).reshape(grid.info.height, grid.info.width)
    pixels = np.where(cells < 0, 205, 255 - cells * 255 // 100).astype(np.uint8)[::-1]
    with open(path, 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (grid.info.width, grid.info.height) + pixels.tobytes())
    origin = grid.info.origin.position
    with open(path.removesuffix('.pgm') + '.yaml', 'w') as f:
        f.write(f'image: {os.path.basename(path)}\nmode: trinary\nresolution: {round(grid.info.resolution, 6)}\n'
                f'origin: [{origin.x:.4f}, {origin.y:.4f}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')


def deadlock_check_off():
    """Build the preload library that stops abseil's false deadlock abort (see nodeadlock.cc)."""
    lib = f'/tmp/nodeadlock-{platform.machine()}.so'
    source = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'nodeadlock.cc')
    subprocess.run(['g++', '-shared', '-fPIC', '-DNDEBUG', '-O2', source, '-o', lib, '-labsl_synchronization'], check=True)
    return {**os.environ, 'LD_PRELOAD': lib}


def call(node, client, request, timeout):
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    return future.result()


def main():
    p = argparse.ArgumentParser()
    p.add_argument('config')
    p.add_argument('bag')
    p.add_argument('out')
    p.add_argument('--duration', type=float)
    p.add_argument('--grid-period', type=float, default=1.0)
    p.add_argument('--map-resolution', type=float, default=0.05)
    p.add_argument('--keep-deadlock-check', action='store_true', help='run Cartographer as shipped')
    args = p.parse_args()

    _, _, changes = open(args.config).read().partition(OVERRIDES)
    changes = changes.replace('return options', '').split('\n')
    truth, offset, scans, has_clock = read_truth(args.bag)
    sent = int((scans <= args.duration).sum()) if args.duration else len(scans)
    binaries = get_package_prefix('cartographer_ros') + '/lib/cartographer_ros/'
    sim = ['--ros-args', '-p', 'use_sim_time:=true']
    log = open(args.out + '.log', 'w')

    def start(cmd, env=None):
        return subprocess.Popen(cmd, env=env, stdout=log, stderr=log, stdin=subprocess.DEVNULL, start_new_session=True)

    env = None if args.keep_deadlock_check else deadlock_check_off()
    alarm = next(iter(glob.glob('/sys/class/hwmon/hwmon*/in0_lcrit_alarm')), None)
    governor = '/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor'
    procs = {}
    rclpy.init()
    node = rclpy.create_node('carto_bench')
    try:
        procs['slam'] = start([binaries + 'cartographer_node', '-collect_metrics',
                               '-configuration_directory', os.path.dirname(os.path.abspath(args.config)),
                               '-configuration_basename', os.path.basename(args.config)] + sim, env)
        procs['grid'] = start([binaries + 'cartographer_occupancy_grid_node', '-resolution', str(args.map_resolution),
                               '-publish_period_sec', str(args.grid_period)] + sim, env)
        metrics = node.create_client(ReadMetrics, 'read_metrics')
        query = node.create_client(TrajectoryQuery, 'trajectory_query')
        if not metrics.wait_for_service(20) or not query.wait_for_service(5):
            raise RuntimeError(f'cartographer did not start, see {log.name}')

        maps = []
        node.create_subscription(OccupancyGrid, 'map', lambda m: maps.__setitem__(slice(None), [m]),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        play = ['ros2', 'bag', 'play', args.bag, '--disable-keyboard-controls'] + ([] if has_clock else ['--clock', '60'])
        if args.duration:
            play += ['--playback-duration', str(args.duration)]
        names = ('slam', 'grid')
        cpu0 = {n: cpu_seconds(procs[n].pid) for n in names}
        t0 = time.monotonic()
        procs['play'] = start(play)
        samples = {k: [] for k in GAUGES}
        rows, matched = [], 0
        timeline = open(args.out.removesuffix('.json') + '.timeline.csv', 'w', newline='', buffering=1)
        busy0, total0 = machine_cpu()
        while procs['play'].poll() is None:
            for n in names:
                if procs[n].poll() is not None:
                    raise RuntimeError(f'{n} exited during replay, see {log.name}')
            result = call(node, metrics, ReadMetrics.Request(), 5)
            families = {f.name: f.metrics for f in result.metric_families} if result else {}
            matched = scans_matched(families) or matched
            busy, total = machine_cpu()
            row = {'t_s': time.monotonic() - t0, 'slam_cpu_s': cpu_seconds(procs['slam'].pid) - cpu0['slam'],
                   'grid_cpu_s': cpu_seconds(procs['grid'].pid) - cpu0['grid'], 'machine_busy_s': busy - busy0,
                   'slam_rss_mb': memory_mb(procs['slam'].pid, 'VmRSS'), 'scans_matched': matched,
                   'temp_c': (read_int('/sys/class/thermal/thermal_zone0/temp') or 0) / 1000,
                   'freq_khz': read_int('/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq'),
                   'undervolt': read_int(alarm) if alarm else None}
            for key, name in GAUGES.items():
                row[key] = max((m.value for m in families.get(name, [])), default=None)
                if row[key] is not None:
                    samples[key].append(row[key])
            if not rows:
                writer = csv.DictWriter(timeline, row)
                writer.writeheader()
            writer.writerow(row)
            rows.append(row)
            time.sleep(1)
        wall = time.monotonic() - t0
        if procs['play'].returncode:
            raise RuntimeError(f'bag play failed, see {log.name}')
        busy, total = machine_cpu()
        queue_at_end = rows[-1]['work_queue_size']
        # Finish queued pose-graph work first, or configs that postpone work would look cheaper.
        idle, last = 0, cpu_seconds(procs['slam'].pid)
        while idle < 3 and time.monotonic() - t0 - wall < 180:
            time.sleep(1)
            now = cpu_seconds(procs['slam'].pid)
            idle, last = idle + 1 if now - last < 0.1 else 0, now
        drain = time.monotonic() - t0 - wall - idle
        cpu = {n: cpu_seconds(procs[n].pid) - cpu0[n] for n in names}
        result = call(node, metrics, ReadMetrics.Request(), 5)
        matched = scans_matched({f.name: f.metrics for f in result.metric_families}) if result else matched
        # cpu_real_time_ratio is sim time per foreground-thread CPU second; rescale to wall time at the replay rate.
        rate = (truth[-1, 0] - truth[0, 0]) / scans[-1] if len(truth) else 1.0  # a robot bag has no simulated time
        load = [rate / r for r in samples['cpu_real_time_ratio'] if r > 0]

        reply = call(node, query, TrajectoryQuery.Request(trajectory_id=0), 30)
        poses = np.array([(stamp(q.header), q.pose.position.x, q.pose.position.y, yaw(q.pose.orientation))
                          for q in reply.trajectory])
        if not len(poses):
            raise RuntimeError('cartographer produced no trajectory')
        out = {
            'config': os.path.basename(args.config).removesuffix('.lua'), 'host': os.environ.get('BENCH_HOST', socket.gethostname()),
            'changes': [c.strip() for c in changes if c.strip()], 'grid_period_s': args.grid_period,
            'bag': os.path.basename(args.bag.rstrip('/')), 'duration': args.duration, 'wall_s': wall, 'status': 'ok',
            'queue_at_end': queue_at_end, 'drain_s': drain, 'deadlock_check': args.keep_deadlock_check,
            'cpu_s': cpu,
            'cpu_percent_of_one_core': {n: 100 * c / wall for n, c in cpu.items()},
            'peak_rss_mb': {n: memory_mb(procs[n].pid, 'VmHWM') for n in names},
            'machine_cpu_percent': 100 * (busy - busy0) / (total - total0),
            'scans_sent': sent, 'scans_matched': matched, 'scan_loss_percent': 100 * (1 - matched / sent),
            'foreground_load_p95': float(np.percentile(load, 95)) if load else None,
            'temp_c_max': max(r['temp_c'] for r in rows) or None,
            'freq_khz_min': min((r['freq_khz'] for r in rows if r['freq_khz']), default=None),
            'undervolt_seen': any(r['undervolt'] for r in rows) if alarm else None,
            'governor': open(governor).read().strip() if os.path.exists(governor) else None,
            'config_sha256': hashlib.sha256(open(args.config, 'rb').read()).hexdigest(),
            'finished': time.strftime('%Y-%m-%d %H:%M:%S'),
            'metrics': {k: {'n': len(v), 'p50': float(np.percentile(v, 50)), 'p95': float(np.percentile(v, 95)),
                            'max': max(v), 'last': v[-1]} for k, v in samples.items() if v},
            'accuracy': accuracy(poses, truth, offset) if len(truth) else {'nodes': len(poses)},
            # Only meaningful when the drive ended at its start pose.
            'end_to_start_m': float(np.linalg.norm(poses[-1, 1:3] - poses[0, 1:3])),
            'end_to_start_deg': abs(math.degrees(math.remainder(poses[-1, 3] - poses[0, 3], 2 * math.pi))),
        }
        deadline = time.monotonic() + 5
        while not maps and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.5)
        if maps:
            cells = np.array(maps[0].data)
            out['occupied_to_free'] = float((cells >= 65).sum() / max(1, ((cells >= 0) & (cells < 35)).sum()))
            out['map_resolution'] = args.map_resolution
            save_map(maps[0], args.out.removesuffix('.json') + '.pgm')
        json.dump(out, open(args.out, 'w'), indent=1)
        print(json.dumps(out, indent=1))
    except Exception as error:
        failed = {'config': os.path.basename(args.config).removesuffix('.lua'), 'changes': [c.strip() for c in changes if c.strip()],
                  'host': os.environ.get('BENCH_HOST', socket.gethostname()), 'status': f'failed: {error}',
                  'bag': os.path.basename(args.bag.rstrip('/')), 'duration': args.duration,
                  'finished': time.strftime('%Y-%m-%d %H:%M:%S')}
        json.dump(failed, open(args.out.removesuffix('.json') + f'.failed{int(time.time())}.json', 'w'), indent=1)
        raise
    finally:
        for proc in procs.values():
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
        for proc in procs.values():
            try:
                proc.wait(30)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
