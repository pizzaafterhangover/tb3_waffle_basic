"""Robot side of a run: start Cartographer (or AMCL) and Nav2 for one experiment and measure what they cost. Runs on the Pi or the PC.

usage: stack.py ID RUN [--bag DIR [--duration SEC]] [--wall-clock] [--lua FILE]      (bench.py calls this)
Without --bag it waits for /scan from drive.py. It stops by itself 5 s after the last scan.
Writes results/RUN.stack.json, .stack.npz, .timeline.csv and .stack.log. CPU counts from the moment Nav2 is active.
Every changed parameter is read back from the running node, because Nav2 ignores a misplaced one without a word.
"""
import argparse
import csv
import hashlib
import json
import os
import platform
import re
import signal
import socket
import subprocess
import sys
import time
import traceback
from pathlib import Path

import numpy as np
import rclpy
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

ROOT = Path(__file__).resolve().parent
CARTO = ROOT.parent / 'carto_bench'
sys.path.insert(0, str(CARTO))
from live import QUIET, children, ns, spin  # noqa: E402
from run import call, cpu_seconds, deadlock_check_off, machine_cpu, memory_mb, read_int, stamp, yaw  # noqa: E402

LUA = CARTO / 'configs/T3_S30_W10.lua'  # candidate of 2026-12-23 23:20; older results: results_G_S15_P100_N120/ and results_T3_S30/
EXES = {'docking_server': 'opennav_docking', 'following_server': 'opennav_following'}
SLAM, GRID = 'online_node', 'cartographer_occupancy_grid_node'
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
SENSOR = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)


def check_domain():
    """Real robots listen on 67-70 and the shells here export those numbers, so only the test domains are accepted."""
    if os.environ.get('ROS_DOMAIN_ID') not in ('90', '92', '93', '94', '95', '85', '86', '87', '88', '89', '96'):
        raise SystemExit(f"ROS_DOMAIN_ID is {os.environ.get('ROS_DOMAIN_ID')}, only 85 to 90 and 92 to 96 are for tests")


def leaves(key, value):
    if isinstance(value, dict):
        for name, inner in value.items():
            yield from leaves(f'{key}.{name}', inner)
    else:
        yield key, value


def wrong_parameters(node, changes, running):
    """Changed parameters that the running nodes do not have, or have with another value."""
    from rcl_interfaces.srv import GetParameters
    bad = []
    for key, value in (leaf for change in changes.items() for leaf in leaves(*change)):
        server, name = key.split('.', 1)
        owner = {'local_costmap': 'controller_server', 'global_costmap': 'planner_server'}.get(server, server)
        if owner not in running:
            continue
        path = f'/{server}/{server}' if server.endswith('_costmap') else f'/{server}'
        client = node.create_client(GetParameters, path + '/get_parameters')
        reply = call(node, client, GetParameters.Request(names=[name]), 10) if client.wait_for_service(10) else None
        actual = parameter_value_to_python(reply.values[0]) if reply and reply.values else None
        if (list(actual) if isinstance(value, list) and actual is not None else actual) != value:
            bad.append(f'{key}: wanted {value}, the node has {actual}')
        node.destroy_client(client)
    return bad


def cost(rows, first, last, name):
    """Average load of one group between two rows, in percent of one core (machine: of all four or more cores)."""
    a, b = rows[first], rows[last]
    if name == 'machine':
        return 100 * (b['machine_busy_s'] - a['machine_busy_s']) / (b['machine_total_s'] - a['machine_total_s'])
    return 100 * (b[name + '_cpu_s'] - a[name + '_cpu_s']) / (b['t_s'] - a['t_s'])


def summarize(rows, groups):
    """Loads over the run, over its last 60 s, and apart for standing and driving (a row is driving if a goal was active)."""
    end = len(rows) - 1
    out = {'cpu_pct': {g: cost(rows, 0, end, g) for g in groups},
           'cpu_pct_last60': {g: cost(rows, max(0, end - 60), end, g) for g in groups}}
    for name, wanted in (('idle', False), ('driving', True)):
        part = [i for i in range(1, end + 1) if rows[i]['driving'] is wanted]
        if len(part) >= 10:
            out['cpu_pct_' + name] = {g: float(np.mean([cost(rows, i - 1, i, g) for i in part])) for g in groups}
    return out


def intervals(times, driving):
    """95th percentile of the time between commands, inside each stretch with an active goal."""
    gaps = [np.diff([t for t in times if a <= t <= b]) for a, b in driving]
    gaps = np.concatenate(gaps) if gaps else np.array([])
    return float(np.percentile(gaps, 95)) if len(gaps) else None


def mem_available():
    return next(int(line.split()[1]) / 1024 for line in open('/proc/meminfo') if line.startswith('MemAvailable'))


def run(args, out):
    from cartographer_ros_msgs.srv import TrajectoryQuery
    from action_msgs.msg import GoalStatusArray
    from geometry_msgs.msg import PolygonStamped, PoseWithCovarianceStamped, TwistStamped
    from sensor_msgs.msg import LaserScan, PointCloud2
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    stem = str(ROOT / 'results' / args.run)
    config = json.loads((ROOT / f'configs/{args.id}.json').read_text())
    servers, amcl = config['launch']['servers'], config['launch'].get('amcl')
    slam, grid = ('amcl', 'map_server') if amcl else (SLAM, GRID)
    out.update(changes=config['changes'], launch=config['launch'], lua=Path(args.lua).stem,
               lua_sha256=hashlib.sha256(Path(args.lua).read_bytes()).hexdigest())  # carto_bench rewrites the file now and then
    lib = f'/tmp/nodeadlock-{platform.machine()}.so'
    if not os.path.exists(lib):  # two runs side by side must not rewrite a library that is in use
        deadlock_check_off()
    received, matched, estimates, commands, updates, stretches, last_scan = [], [], [], [], [], [], 0.0

    def on_scan(m):
        nonlocal last_scan
        last_scan = time.monotonic()
        received.append(ns(m.header))

    def on_status(m):
        active = any(s.status in (1, 2, 3) for s in m.status_list)
        now = time.monotonic()
        if active and (not stretches or stretches[-1][1]):
            stretches.append([now, None])
        elif not active and stretches and not stretches[-1][1]:
            stretches[-1][1] = now

    procs = {}
    node = rclpy.create_node('nav_stack')
    try:
        spin(node, time.monotonic() + 3)
        others = set(node.get_node_names()) & {*servers, 'cartographer_node', 'online_node', 'amcl', 'map_server', 'diff_drive_controller'}
        if others:
            raise RuntimeError(f'already running on this domain: {sorted(others)}')
        node.create_subscription(LaserScan, '/scan', on_scan, SENSOR)
        node.create_subscription(PointCloud2, '/scan_matched_points2', lambda m: matched.append(1), 50, raw=True)
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda m: estimates.append(
            (stamp(m.header), m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation))), 50)
        node.create_subscription(TwistStamped, '/cmd_vel_nav', lambda m: commands.append(time.monotonic()), 50, raw=True)
        node.create_subscription(PolygonStamped, '/local_costmap/published_footprint',  # sent once per update of the costmap
                                 lambda m: updates.append(time.monotonic()), 50, raw=True)
        node.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', on_status, LATCHED)
        if not args.bag:
            print('waiting for drive.py', flush=True)
            world = []
            node.create_subscription(String, '/nav_bench/run', lambda m: world.append(m.data), LATCHED)
            end = time.monotonic() + args.wait
            while not (received and args.run in world):
                if time.monotonic() > end:
                    raise RuntimeError(f'drive.py {args.run} did not start in time')
                rclpy.spin_once(node, timeout_sec=1)
        log = open(stem + '.stack.log', 'w')

        def start(name, cmd):
            procs[name] = subprocess.Popen(cmd, stdout=log, stderr=log, stdin=subprocess.DEVNULL, start_new_session=True)
        start('launch', ['ros2', 'launch', str(ROOT / 'stack.launch.py'), f'config:={ROOT}/configs/{args.id}',
                         f'lua:={os.path.abspath(args.lua)}', f'preload:={lib}', f'sim_time:={str(not args.wall_clock).lower()}'])
        query = node.create_client(TrajectoryQuery, '/trajectory_query')
        if not amcl and not query.wait_for_service(60):
            raise RuntimeError(f'Cartographer did not start, see {log.name}')
        if args.bag:
            start('play', ['ros2', 'bag', 'play', args.bag, '--disable-keyboard-controls',
                           *(['--playback-duration', str(args.duration)] if args.duration else []),
                           *(['--exclude-topics', '/clock'] if args.wall_clock else [])])
        if servers:
            active = node.create_client(Trigger, '/lifecycle_manager_nav2/is_active')
            end = time.monotonic() + 28  # normally 5-15 s; it hangs for good when the lifecycle manager loses a reply or a costmap server never gets /clock (simulation only)
            while not (active.service_is_ready() and (reply := call(node, active, Trigger.Request(), 2)) and reply.success):
                if time.monotonic() > end:
                    raise RuntimeError(f'Nav2 did not become active, see {log.name}')
                spin(node, time.monotonic() + 0.5)
            if bad := wrong_parameters(node, config['changes'], [*servers, 'amcl'] if amcl else servers):
                raise RuntimeError('parameters not applied: ' + '; '.join(bad))
        else:
            spin(node, time.monotonic() + 15)

        found = children(procs['launch'].pid)
        nav = {'component_container', 'lifecycle_manager'} if config['launch']['composition'] else \
            {'lifecycle_manager', *(EXES.get(s, s) for s in servers)} if servers else set()
        missing = ({slam, grid} | nav) - set(found) - ({'lifecycle_manager'} if config['launch']['composition'] else set())
        if missing:
            raise RuntimeError(f'not running: {sorted(missing)}, see {log.name}')
        pids = {'slam': found[slam], 'grid': found[grid], **{n: found[n] for n in sorted(nav) if n in found}}
        nav = [n for n in pids if n not in ('slam', 'grid')]

        def totals():
            cpu = {n: cpu_seconds(pid) for n, pid in pids.items()}
            busy, total = machine_cpu()
            return {**{n + '_cpu_s': c for n, c in cpu.items()}, 'nav_cpu_s': sum(cpu[n] for n in nav),
                    'bench_cpu_s': cpu_seconds(os.getpid()), 'machine_busy_s': busy, 'machine_total_s': total}
        ready = node.create_publisher(String, '/nav_bench/ready', LATCHED)
        ready.publish(String(data=args.run))
        print('ready', flush=True)
        t0, before, rows = time.monotonic(), totals(), []
        scans0, matched0 = len(received), len(matched)
        with open(stem + '.timeline.csv', 'w', newline='', buffering=1) as timeline:
            while True:
                gone = [n for n, pid in pids.items() if not os.path.exists(f'/proc/{pid}')]
                if gone:
                    raise RuntimeError(f'{gone} ended during the run, see {log.name}')
                row = {'t_s': time.monotonic() - t0, **{k: v - before[k] for k, v in totals().items()},
                       'driving': bool(stretches and not stretches[-1][1]),
                       'nav_rss_mb': sum(memory_mb(pids[n], 'VmRSS') for n in nav), 'mem_available_mb': mem_available(),
                       'temp_c': (read_int('/sys/class/thermal/thermal_zone0/temp') or 0) / 1000,
                       'freq_khz': read_int('/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq')}
                if not rows:
                    writer = csv.DictWriter(timeline, row)
                    writer.writeheader()
                writer.writerow(row)
                if time.monotonic() - max(last_scan, t0) > QUIET:  # a small stack is ready before the first scan
                    break
                rows.append(row)
                spin(node, t0 + len(rows))
        end = last_scan
        rows = [r for r in rows if r['t_s'] <= end - t0 + 1]
        if len(rows) < 30:
            raise RuntimeError(f'only {len(rows)} s were measured')
        if stretches and not stretches[-1][1]:
            stretches[-1][1] = end

        reply = None if amcl else call(node, query, TrajectoryQuery.Request(trajectory_id=0), 30)
        poses = np.array([(stamp(q.header), q.pose.position.x, q.pose.position.y, yaw(q.pose.orientation))
                          for q in (reply.trajectory if reply else [])] or estimates).reshape(-1, 4)
        log.flush()
        text = open(log.name).read()
        cycles = len([t for t in commands if any(a <= t <= b for a, b in stretches)])
        # The clock of a simulation comes in steps of 16 ms, so Nav2 also complains about cycles that were in time.
        rates = re.findall(r'Control loop missed its desired rate of ([\d.]+) Hz. Current loop rate is ([\d.]+)', text)
        misses = sum(float(now) < 0.9 * float(wanted) for wanted, now in rates)
        seen = [t for t in updates if t0 <= t <= end]
        out.update(
            status='ok', window_s=end - t0, **summarize(rows, ['nav', *pids, 'bench', 'machine']),
            peak_rss_mb={n: memory_mb(pid, 'VmHWM') for n, pid in pids.items()}, nav_rss_mb_max=max(r['nav_rss_mb'] for r in rows),
            mem_available_mb_min=min(r['mem_available_mb'] for r in rows),
            control_cycles=cycles, control_misses=misses, control_miss_pct=100 * misses / cycles if cycles else None,
            command_interval_p95_s=intervals(commands, stretches),
            local_costmap_hz=(len(seen) - 1) / (seen[-1] - seen[0]) if len(seen) > 1 else None,
            scan_loss_pct=None if amcl else 100 * (1 - (len(matched) - matched0) / max(1, len(received) - scans0)),
            temp_c_max=max(r['temp_c'] for r in rows) or None,
            freq_khz_min=min((r['freq_khz'] for r in rows if r['freq_khz']), default=None),
            finished=time.strftime('%Y-%m-%d %H:%M:%S'))
        np.savez_compressed(stem + '.stack.npz', poses=poses)
        Path(stem + '.stack.json').write_text(json.dumps(out, indent=1))
        print(json.dumps({k: out[k] for k in ('cpu_pct', 'control_miss_pct', 'local_costmap_hz', 'scan_loss_pct')}))
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # a second Ctrl-C would leave nodes behind
        for proc in procs.values():
            for sig in (signal.SIGINT, signal.SIGKILL):
                try:
                    os.killpg(proc.pid, sig)
                    proc.wait(4)  # everything is saved, and the costmap servers never finish on SIGINT
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    pass


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('id')
    p.add_argument('run')
    p.add_argument('--bag')
    p.add_argument('--duration', type=float)
    p.add_argument('--wait', type=float, default=180, help='seconds until drive.py must be there')
    p.add_argument('--wall-clock', action='store_true', help='with --bag: no /clock, as on the real robot. Only the CPU of idle servers is valid')
    p.add_argument('--lua', default=str(LUA))
    args = p.parse_args()
    check_domain()
    if (ROOT / f'results/{args.run}.stack.json').exists():
        raise SystemExit(f'{args.run} already exists')
    out = {'id': args.id, 'run': args.run, 'host': os.environ.get('BENCH_HOST', socket.gethostname()),
           'bag': Path(args.bag).name if args.bag else None}
    rclpy.init()
    code = 1
    try:
        run(args, out)
        code = 0
    except Exception as error:
        failed = ROOT / f'results/{args.run}.stack.failed{int(time.time())}.json'
        failed.write_text(json.dumps({**out, 'status': f'failed: {error}', 'finished': time.strftime('%Y-%m-%d %H:%M:%S')}, indent=1))
        traceback.print_exc()
        log = ROOT / f'results/{args.run}.stack.log'
        if log.exists():  # the next attempt overwrites it
            failed.with_suffix('.log').write_bytes(log.read_bytes())
    finally:  # closing ROS the normal way hung for good after one of the first runs; everything is saved by now
        sys.stdout.flush()
        os._exit(code)


if __name__ == '__main__':
    main()
