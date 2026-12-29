"""Measure Cartographer on the Pi while Gazebo on the PC drives, then score it against the recorded ground truth.

usage, in this order (use an otherwise empty ROS domain 90):
  Pi: live.py pi CONFIG.lua OUT.json     launch Cartographer, wait for the PC, stop by itself after the drive
  PC: CARTO_LIVE=1 python3 gazebo/make_bag.py BAG [--laps N] [--seed N]
  PC: rsync -a pi:carto_bench/results/ results/ && python3 live.py score OUT.json BAG
  live.py test                           check the calculations, without any ROS traffic
OUT.json has the fields of run.py, so sweep.py --ledger reads it. online_node does not collect Cartographer's metrics,
so foreground_load_p95 and the work queue stay null; main_thread_load_p95 is a 1 s average and not the same number.
"""
import argparse
import csv
import glob
import hashlib
import json
import math
import os
import signal
import socket
import subprocess
import time

import numpy as np
import rclpy
import rosbag2_py
from cartographer_ros_msgs.srv import TrajectoryQuery
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan, PointCloud2

from run import (OVERRIDES, accuracy, call, cpu_seconds, deadlock_check_off, machine_cpu, memory_mb, read_int, read_truth,
                 save_map, stamp, yaw)

NODES = {'slam': 'online_node', 'grid': 'cartographer_occupancy_grid_node'}
QUIET = 5  # seconds without a scan that mean the drive is over
MIN_RATE = 0.95


def use_domain(env):
    """Real robots listen on 67-70 and the Pi's shell exports 70, so anything but the test domain is refused."""
    if env.setdefault('ROS_DOMAIN_ID', '90') != '90':
        raise SystemExit(f"ROS_DOMAIN_ID is {env['ROS_DOMAIN_ID']}, this tool only runs on 90: export ROS_DOMAIN_ID=90")
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'SUBNET'
    env.pop('ROS_LOCALHOST_ONLY', None)


def children(parent):
    """{executable name: PID} of the direct children; ros2 launch starts the nodes that way."""
    found = {}
    for path in glob.glob('/proc/[0-9]*/stat'):
        try:
            if int(open(path).read().rsplit(')', 1)[1].split()[1]) == parent:
                pid = path.split('/')[2]
                found[os.path.basename(os.readlink(f'/proc/{pid}/exe'))] = int(pid)
        except OSError:  # it ended meanwhile, or it belongs to another user
            pass
    return found


def ns(header):
    return header.stamp.sec * 10**9 + header.stamp.nanosec


def spin(node, end):
    while (left := end - time.monotonic()) > 0:
        rclpy.spin_once(node, timeout_sec=left)


def summarize(rows, wall):
    """Costs of a drive that ended at `wall` seconds. Like run.py, CPU seconds include the work queued at that moment."""
    drive = [r for r in rows if r['t_s'] <= wall + 1]  # later the clock and the temperature fall
    busy = [r['t_s'] for before, r in zip(rows, rows[1:]) if r['slam_cpu_s'] - before['slam_cpu_s'] >= 0.1]
    load = np.diff([r['foreground_cpu_s'] for r in drive]) / np.diff([r['t_s'] for r in drive])
    cpu = {n: rows[-1][n + '_cpu_s'] for n in NODES}
    undervolt = [r['undervolt'] for r in drive if r['undervolt'] is not None]
    return {
        'wall_s': wall, 'drain_s': max(0.0, busy[-1] - wall) if busy else 0.0,
        'cpu_s': cpu, 'cpu_percent_of_one_core': {n: 100 * c / wall for n, c in cpu.items()},
        'machine_cpu_percent': 100 * drive[-1]['machine_busy_s'] / drive[-1]['machine_total_s'],
        'main_thread_load_p95': float(np.percentile(load, 95)),
        'temp_c_max': max(r['temp_c'] for r in drive) or None,
        'freq_khz_min': min((r['freq_khz'] for r in drive if r['freq_khz']), default=None),
        'undervolt_seen': any(undervolt) if undervolt else None,
    }


def end_error(poses, truth, offset):
    """Error at the last node, after the best fit of the whole path like ATE, and with the first node on its true pose.

    Global optimization can turn the first node, so the second one also contains the error of the start.
    """
    a = np.interp(poses[:, 0], truth[:, 0], np.unwrap(truth[:, 3]))
    x, y = (np.interp(poses[:, 0], truth[:, 0], truth[:, i]) for i in (1, 2))
    ref = x + 1j * y + complex(*offset) * np.exp(1j * a)
    est, b = poses[:, 1] + 1j * poses[:, 2], poses[:, 3]
    fit = np.angle(np.vdot(est - est.mean(), ref - ref.mean()))
    out = {}
    for name, turn, e, r in (('end_error', fit, est.mean(), ref.mean()), ('end_error_from_start', a[0] - b[0], est[0], ref[0])):
        out[name + '_m'] = float(abs((est[-1] - e) * np.exp(1j * turn) - (ref[-1] - r)))
        out[name + '_deg'] = abs(math.degrees(math.remainder(b[-1] + turn - a[-1], 2 * math.pi)))
    return out


def grade(sent, clock, received, matched, truth, offset, poses):
    """Scan loss, real-time factor and accuracy. Scan stamps are in ns; `clock` is when the PC recorded each sent scan."""
    rate = float((sent[-1] - sent[0]) / (clock[-1] - clock[0]))
    arrived = int(np.isin(sent, received).sum())
    # Cartographer stamps a result with the last beam of its scan, less than 0.1 s after the header.
    used = int(((matched >= sent[0]) & (matched < sent[-1] + 10**8)).sum())
    inside = poses[(poses[:, 0] >= truth[0, 0]) & (poses[:, 0] <= truth[-1, 0])]
    if not arrived or len(inside) < 2:
        raise SystemExit('no scan or pose in common: this bag and this result are not from the same drive')
    gap = float(max(inside[0, 0] - truth[0, 0], truth[-1, 0] - inside[-1, 0]))
    problems = [f'real-time factor {rate:.3f} < {MIN_RATE}'] if rate < MIN_RATE else []
    if gap > 6:  # a standing robot still adds a node every 5 s
        problems.append(f'the estimate misses {gap:.0f} s at one end of the drive')
    return {
        'status': 'invalid: ' + '; '.join(problems) if problems else 'ok',
        'real_time_factor': rate, 'estimate_gap_s': gap,
        'scans_sent': len(sent), 'scans_received': arrived, 'scan_receive_percent': 100 * arrived / len(sent),
        'scans_matched': used, 'scan_loss_percent': 100 * (1 - used / len(sent)),
        'accuracy': accuracy(poses, truth, offset), **end_error(inside, truth, offset),
        'end_to_start_m': float(np.linalg.norm(poses[-1, 1:3] - poses[0, 1:3])),
        'end_to_start_deg': abs(math.degrees(math.remainder(poses[-1, 3] - poses[0, 3], 2 * math.pi))),
    }


def pi(config, path, keep_deadlock_check):
    stem = path.removesuffix('.json')
    if os.path.exists(stem + '.pi'):
        raise SystemExit(f'{stem}.pi already exists, give this run another name')
    _, _, changes = open(config).read().partition(OVERRIDES)
    out = {'config': os.path.basename(config).removesuffix('.lua'), 'host': os.environ.get('BENCH_HOST', socket.gethostname()),
           'changes': [c.strip() for c in changes.replace('return options', '').split('\n') if c.strip()], 'duration': None}
    alarm = next(iter(glob.glob('/sys/class/hwmon/hwmon*/in0_lcrit_alarm')), None)
    governor = '/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor'
    received, matched, maps, last_scan = [], [], [], 0.0

    def on_scan(m):
        nonlocal last_scan
        last_scan = time.monotonic()
        received.append(ns(m.header))

    launch = None
    rclpy.init()
    node = rclpy.create_node('carto_live')
    try:
        spin(node, time.monotonic() + 3)
        others = [n for n in node.get_node_names() if n != 'carto_live' and not n.startswith('_')]
        if others:
            raise RuntimeError(f'other nodes are already on domain 90, stop them first: {others}')
        # Best effort like Cartographer's own subscription, so a scan lost on the network is lost here as well.
        node.create_subscription(LaserScan, '/scan', on_scan, QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT))
        # Published once per matched scan. If two are matched between two pose timers only one shows: loss is an upper bound.
        node.create_subscription(PointCloud2, '/scan_matched_points2', lambda m: matched.append(ns(m.header)), 50)
        query = node.create_client(TrajectoryQuery, '/trajectory_query')
        log = open(path + '.log', 'w')
        launch = subprocess.Popen(
            ['ros2', 'launch', 'turtlebot3_manipulation_cartographer', 'cartographer.launch.py', 'use_sim_time:=true',
             'cartographer_config_dir:=' + os.path.dirname(os.path.abspath(config)),
             'configuration_basename:=' + os.path.basename(config)],
            env=None if keep_deadlock_check else deadlock_check_off(),
            stdout=log, stderr=log, stdin=subprocess.DEVNULL, start_new_session=True)
        if not query.wait_for_service(60):
            raise RuntimeError(f'cartographer did not start, see {log.name}')
        end = time.monotonic() + 20
        while not set(NODES.values()) <= (found := children(launch.pid)).keys():
            if time.monotonic() > end:
                raise RuntimeError(f'a Cartographer node is not running, see {log.name}')
            time.sleep(0.5)
        pids = {n: found[name] for n, name in NODES.items()}
        print(f'Cartographer runs as {pids}. Start make_bag.py on the PC with CARTO_LIVE=1 now.', flush=True)
        end = time.monotonic() + 600
        while not received:
            if time.monotonic() > end:
                raise RuntimeError('no /scan from the PC for 10 minutes')
            rclpy.spin_once(node, timeout_sec=1)

        def totals():
            busy, total = machine_cpu()
            return {**{n + '_cpu_s': cpu_seconds(pid) for n, pid in pids.items()},
                    'foreground_cpu_s': cpu_seconds(f"{pids['slam']}/task/{pids['slam']}"),  # the main thread matches scans
                    'machine_busy_s': busy, 'machine_total_s': total}
        t0, before = time.monotonic(), totals()
        rows, idle = [], 0
        with open(stem + '.timeline.csv', 'w', newline='', buffering=1) as timeline:
            while True:
                for n, pid in pids.items():
                    if not os.path.exists(f'/proc/{pid}'):
                        raise RuntimeError(f'{NODES[n]} exited during the drive, see {log.name}')
                row = {'t_s': time.monotonic() - t0, **{k: v - before[k] for k, v in totals().items()},
                       'slam_rss_mb': memory_mb(pids['slam'], 'VmRSS'),
                       'scans_received': len(received), 'scans_matched': len(matched),
                       'temp_c': (read_int('/sys/class/thermal/thermal_zone0/temp') or 0) / 1000,
                       'freq_khz': read_int('/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq'),
                       'undervolt': read_int(alarm) if alarm else None}
                if not rows:
                    writer = csv.DictWriter(timeline, row)
                    writer.writeheader()
                writer.writerow(row)
                idle = idle + 1 if rows and row['slam_cpu_s'] - rows[-1]['slam_cpu_s'] < 0.1 else 0
                rows.append(row)
                quiet = time.monotonic() - last_scan
                if quiet > QUIET and idle >= 3 or quiet > 180:
                    break
                spin(node, t0 + len(rows))

        reply = call(node, query, TrajectoryQuery.Request(trajectory_id=0), 30)
        if not reply or not reply.trajectory:
            raise RuntimeError('cartographer returned no trajectory')
        poses = np.array([(stamp(q.header), q.pose.position.x, q.pose.position.y, yaw(q.pose.orientation))
                          for q in reply.trajectory])
        out.update(
            # The launch file cannot change the grid period, so it is the default of the grid node.
            grid_period_s=1.0, deadlock_check=keep_deadlock_check, **summarize(rows, last_scan - t0),
            peak_rss_mb={n: memory_mb(pid, 'VmHWM') for n, pid in pids.items()},
            foreground_load_p95=None, queue_at_end=None, metrics={},
            governor=open(governor).read().strip() if os.path.exists(governor) else None,
            config_sha256=hashlib.sha256(open(config, 'rb').read()).hexdigest(), finished=time.strftime('%Y-%m-%d %H:%M:%S'))
        # Asked for only now, so that the drive does not pay for sending the map here as well.
        node.create_subscription(OccupancyGrid, '/map', lambda m: maps.__setitem__(slice(None), [m]),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        end = time.monotonic() + 5
        while not maps and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.5)
        if maps:
            cells = np.array(maps[0].data)
            out['occupied_to_free'] = float((cells >= 65).sum() / max(1, ((cells >= 0) & (cells < 35)).sum()))
            save_map(maps[0], stem + '.pgm')
        np.savez_compressed(stem + '.pi.npz', poses=poses, received=received, matched=matched)
        # Not *.json: the ledger must not list an unscored run, and a later rsync must not overwrite the scored one.
        json.dump(out, open(stem + '.pi', 'w'), indent=1)
        print(f'{stem}.pi: {len(received)} scans, {len(poses)} nodes. Copy results/ to the PC and run live.py score there.')
    except Exception as error:
        json.dump({**out, 'status': f'failed: {error}', 'bag': None, 'finished': time.strftime('%Y-%m-%d %H:%M:%S')},
                  open(stem + f'.failed{int(time.time())}.json', 'w'), indent=1)
        raise
    finally:
        if launch:
            for sig in (signal.SIGINT, signal.SIGKILL):  # the second one only finds nodes that launch left behind
                try:
                    os.killpg(launch.pid, sig)
                    launch.wait(30)
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    pass
        node.destroy_node()
        rclpy.shutdown()


def score(path, bag):
    stem = path.removesuffix('.json')
    out, raw = json.load(open(stem + '.pi')), np.load(stem + '.pi.npz')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/scan']))
    scans = []
    while reader.has_next():
        _, data, clock = reader.read_next()
        scans.append((ns(deserialize_message(data, LaserScan).header), clock))
    truth, offset, _, _ = read_truth(bag)
    if len(scans) < 2 or len(truth) < 2:
        raise SystemExit(f'{bag} has no /scan or no /ground_truth')
    out.update(bag=os.path.basename(bag.rstrip('/')),
               **grade(*np.array(scans).T, raw['received'], raw['matched'], truth, offset, raw['poses']))
    json.dump(out, open(path, 'w'), indent=1)
    print(json.dumps(out, indent=1))


def test():
    for wrong in ('28', '70'):
        try:
            use_domain({'ROS_DOMAIN_ID': wrong})
        except SystemExit:
            continue
        raise AssertionError(f'domain {wrong} was accepted')
    env = {'ROS_LOCALHOST_ONLY': '1'}
    use_domain(env)
    assert env == {'ROS_DOMAIN_ID': '90', 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET'}
    assert os.getpid() in children(os.getppid()).values()

    # A 100 s drive at 60 % of a core, 2 s of queued work, then idle with a low clock.
    rows = [{'t_s': t, 'slam_cpu_s': 0.6 * min(t, 102), 'grid_cpu_s': 0.03 * t, 'foreground_cpu_s': 0.25 * min(t, 100),
             'machine_busy_s': 0.8 * min(t, 102), 'machine_total_s': 4.0 * t, 'temp_c': 60.0 if t <= 100 else 70.0,
             'freq_khz': 1800000 if t <= 100 else 600000, 'undervolt': 0} for t in range(109)]
    cost = summarize(rows, 99.5)
    assert np.isclose(cost['cpu_s']['slam'], 61.2) and np.isclose(cost['machine_cpu_percent'], 20)
    assert np.isclose(cost['main_thread_load_p95'], 0.25) and np.isclose(cost['drain_s'], 2.5)
    assert (cost['temp_c_max'], cost['freq_khz_min'], cost['undervolt_seen']) == (60.0, 1800000, False)

    # A drive around a circle; the estimate lives in a rotated and shifted map frame and starts before the recording.
    t = np.arange(0, 100, 0.02)
    truth = np.c_[t, 2 * np.cos(t / 10), 2 * np.sin(t / 10), np.arctan2(np.cos(t / 10), -np.sin(t / 10))]
    c, s = math.cos(0.7), math.sin(0.7)
    poses = np.c_[t, truth[:, 1] * c - truth[:, 2] * s + 5, truth[:, 1] * s + truth[:, 2] * c - 1, truth[:, 3] + 0.7][::10]
    sent = (np.arange(50, 990) * 10**8).astype(np.int64)
    clock = sent + 1_797_000_000 * 10**9
    truth = truth[t >= 4.9]
    whole = grade(sent, clock, sent, sent + 99_750_000, truth, (0.0, 0.0), poses)
    assert whole['status'] == 'ok' and whole['accuracy']['ate_rmse_m'] < 1e-3 and whole['end_error_m'] < 1e-3
    assert whole['end_error_from_start_m'] < 1e-3 and whole['end_error_from_start_deg'] < 0.1
    assert whole['end_error_deg'] < 0.1 and whole['scan_loss_percent'] == 0 and whole['scan_receive_percent'] == 100
    assert np.isclose(whole['real_time_factor'], 1)
    poses[-1, 1:3] += (0.06, 0.08)
    early = np.r_[sent[0] - 10**8, sent] + 99_750_000  # Cartographer also matched the scan before the recording
    lossy = grade(sent, clock[0] + (clock - clock[0]) * 10 // 9, sent[47:], early[:-94], truth, (0.0, 0.0), poses)
    assert np.isclose(lossy['end_error_m'], 0.1, atol=2e-3) and np.isclose(lossy['end_error_from_start_m'], 0.1, atol=2e-3)
    assert lossy['status'] == 'invalid: real-time factor 0.900 < 0.95'
    assert np.isclose(lossy['scan_receive_percent'], 95) and np.isclose(lossy['scan_loss_percent'], 10)
    turned = poses.copy()
    turned[:, 3] += np.where(t[::10] < 5.1, math.radians(18), 0)  # only the first nodes: the end is unchanged
    turned = grade(sent, clock, sent, sent, truth, (0.0, 0.0), turned)
    assert np.isclose(turned['end_error_m'], lossy['end_error_m']) and turned['end_error_deg'] < 0.1
    assert np.isclose(turned['end_error_from_start_deg'], 18, atol=0.1) and turned['end_error_from_start_m'] > 0.3
    cut = grade(sent, clock, sent, sent, truth, (0.0, 0.0), poses[poses[:, 0] < 60])
    assert cut['status'].startswith('invalid: the estimate misses 40 s')
    print('ok')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='command', required=True)
    run = sub.add_parser('pi')
    run.add_argument('config')
    run.add_argument('out')
    run.add_argument('--keep-deadlock-check', action='store_true', help='run the nodes exactly as shipped, as in run.py')
    rate = sub.add_parser('score')
    rate.add_argument('out')
    rate.add_argument('bag')
    sub.add_parser('test')
    args = p.parse_args()
    if args.command == 'pi':
        use_domain(os.environ)
        pi(args.config, args.out, args.keep_deadlock_check)
    elif args.command == 'score':
        score(args.out, args.bag)
    else:
        test()


if __name__ == '__main__':
    main()
