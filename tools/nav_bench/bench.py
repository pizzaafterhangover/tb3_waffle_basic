"""Run lists of tests, collect the results and judge them. Finished runs are skipped, so every list can be resumed.

On the PC:  bench.py p ID ... [--seeds 21,22,23] [--courses forward,box] [--jobs 2]     Gazebo + Cartographer + Nav2, driving
            bench.py l-pc ID ... [--seeds ...] [--courses ...]                          the simulator for l-pi
            bench.py ledger                                                             results/results.csv
            bench.py judge BASE ID ...                                                  the drives against those of BASE
On the Pi:  bench.py r ID ... [--repeat 2]                                              replays a bag, CPU only
            bench.py l-pi ID ... (same arguments as l-pc)                               Cartographer + Nav2 on the Pi
Runs come in a random but repeatable order, so slow drift is not mistaken for an effect.
"""
import argparse
import csv
import json
import os
import queue
import random
import re
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import numpy as np

from locks import broken_ports

ROOT = Path(__file__).resolve().parent
RESULTS = ROOT / 'results'
LANES = [(str(d), f'{c},{c + 1}') for d, c in zip((92, 93, 94, 95, 85, 86, 87, 88, 89, 96), range(4, 24, 2))][int(os.environ.get('FIRST_LANE', 0)):]  # domain, cores; one drive keeps about one core busy
ATTEMPTS = 6  # Nav2 or the Gazebo bridge sometimes hangs while it starts; the ledger counts it in failed_attempts
# Limits against BASE, fixed on 2026-12-23 before any result: see src/docs/nav2-optimization-prompt.md.
# PATH_LOSS was 0.01 until five equal drives of F1 differed by 0.033 m; changed before any candidate was driven.
WALL_LOSS, WALL_MIN, BOX_LOSS, PATH_LOSS, GOAL_LOSS, SLOWER = 0.02, 0.05, 0.03, 0.02, 0.01, 1.05


def load(path):
    return json.loads(path.read_text()) if path.exists() else None


def check_config(name, on_pi):
    """Refuse to add runs to an ID whose parameters changed since its earlier runs."""
    config = load(ROOT / f'configs/{name}.json')
    if not config:
        raise SystemExit(f'configs/{name}.json is missing: run configs.py on the PC')
    if on_pi and config['pc_only']:
        raise SystemExit(f'{name} turns a safety function off and is only for Gazebo')
    for path in RESULTS.glob(f'{name}_*.stack.json'):
        old = load(path)
        if old['id'] == name and (old['changes'], old['launch']) != (config['changes'], config['launch']):
            raise SystemExit(f'{path.stem} was run with other parameters. Give the new experiment a new ID.')


def execute(cmds, env, cores=None, limit=1800):
    """Run the commands at the same time; True if all of them succeeded."""
    for name in broken_ports():
        print('removed a broken shared memory port:', name, flush=True)
    prefix = ['taskset', '-c', cores] if cores else []
    procs = [subprocess.Popen([*prefix, sys.executable, *map(str, c)], env={**os.environ, **env}, cwd=ROOT,
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) for c in cmds]
    end = time.monotonic() + limit
    while any(p.poll() is None for p in procs):
        if any(p.poll() for p in procs) or time.monotonic() > end:  # the other half has nothing to wait for
            for proc in procs:
                if proc.poll() is None:
                    proc.send_signal(2)  # like Ctrl-C, so that it stops its own nodes
                    proc.wait(60)
        time.sleep(0.5)
    return not any(p.returncode for p in procs)


def drives(args, kind):
    if args.batch:  # [{id, seeds, courses, tag, push, ...}, ...]: different kinds of drives from one queue, first line first
        parts = [argparse.Namespace(**{**vars(args), 'batch': None, **{k: v for k, v in part.items() if k != 'id'}, 'ids': [part['id']]}) for part in json.loads(Path(args.batch).read_text())]
        return [(*job[:4], part) for part in parts for job in drives(part, kind)]
    jobs = [(f'{name}_{kind}_{course}_s{seed}' + (f'_{args.tag}' if args.tag else ''), name, course, seed)
            for name in args.ids for course in args.courses.split(',') for seed in args.seeds.split(',')]
    return [(*job, args) for job in random.Random(0).sample(jobs, len(jobs))]


def finished(run, *parts):
    return all((RESULTS / f'{run}.{part}.json').exists() for part in parts)


def driver(args, run, course, seed):
    return ['drive.py', run, '--seed', seed, '--course', course, '--idle', args.idle, *(['--fake'] if args.fake else []), *(['--push'] if args.push else []), *(['--blink', args.blink] if args.blink else []),
            *(['--push-wait', args.push_wait] if args.push_wait else []), *(['--hold', args.hold] if args.hold else []), *(['--kick', args.kick] if args.kick else []), *(['--stay'] if args.stay else [])]


def run_p(args):
    jobs, failed = queue.Queue(), []
    for job in drives(args, 'T' if args.fake else 'P'):  # tests of the tools never mix with results
        if not finished(job[0], 'stack', 'drive'):
            jobs.put(job)

    def busy(domain):
        for pid in subprocess.run(['pgrep', '-f', 'drive.py|stack.py'], capture_output=True, text=True).stdout.split():
            try:
                if f'ROS_DOMAIN_ID={domain}'.encode() in Path(f'/proc/{pid}/environ').read_bytes().split(b'\0'):
                    return True
            except OSError:
                pass

    def worker(domain, cores):
        while busy(domain):  # another bench.py left a drive there
            time.sleep(3)
        while True:
            try:
                run, name, course, seed, own = jobs.get_nowait()
            except queue.Empty:
                return
            for attempt in range(ATTEMPTS):
                for part in ('stack', 'drive'):  # one half of a failed pair is of no use
                    (RESULTS / f'{run}.{part}.json').unlink(missing_ok=True)
                ok = execute([['stack.py', name, run, *lua(args)], driver(own, run, course, seed)],
                             {'ROS_DOMAIN_ID': domain, 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST', 'BENCH_HOST': 'pc'}, cores)
                print(time.strftime('%H:%M:%S'), run, 'ok' if ok else 'FAILED', flush=True)
                if ok:
                    break
            else:
                failed.append(run)
    threads = [threading.Thread(target=worker, args=lane) for lane in LANES[:args.jobs]]
    for i, thread in enumerate(threads):
        time.sleep(4 * bool(i))  # started together, Cartographer sometimes loses a scan
        thread.start()
    for thread in threads:
        thread.join()
    return failed


def in_sequence(jobs, command, parts, env):
    failed = []
    for i, job in enumerate(jobs):
        if finished(job[0], *parts):
            continue
        for attempt in range(ATTEMPTS):
            time.sleep(60 if i else 5)  # let the Pi cool down
            ok = execute([command(job)], env)
            print(time.strftime('%H:%M:%S'), job[0], 'ok' if ok else 'FAILED', flush=True)
            if ok:
                break
        else:
            failed.append(job[0])
    return failed


def run_r(args):
    jobs = [(f'{name}_R_r{i}', name) for i in range(1, args.repeat + 1) for name in random.Random(i).sample(args.ids, len(args.ids))]
    return in_sequence(jobs, lambda j: ['stack.py', j[1], j[0], '--bag', args.bag, '--duration', 120, *lua(args)], ['stack'],
                       {'ROS_DOMAIN_ID': '90', 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST', 'BENCH_HOST': 'pi'})


def lua(args):
    return ['--lua', args.lua] if args.lua else []


def run_l(args, on_pi):
    """Both sides go through the same list and meet by the name of the run."""
    if not os.environ.get('ROS_STATIC_PEERS'):  # on 2026-12-24 a stranger's opencr_driver appeared on this domain; it must never hear our /cmd_vel
        raise SystemExit('set ROS_STATIC_PEERS to the address of the other machine, so that nobody else on the network sees the test')
    env = {'ROS_DOMAIN_ID': '90', 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST', 'BENCH_HOST': 'pi' if on_pi else 'pc'}
    if on_pi:
        return in_sequence(drives(args, 'L'), lambda j: ['stack.py', j[1], j[0], '--wait', 300, *lua(args)], ['stack'], env)
    return in_sequence(drives(args, 'L'), lambda j: [*driver(j[4], j[0], *j[2:4]), '--wait', 300], ['drive'], env)


COLUMNS = ['run', 'id', 'kind', 'course', 'seed', 'host', 'world', 'status', 'nav_cpu_pct', 'nav_cpu_idle_pct', 'nav_cpu_driving_pct',
           'slam_cpu_pct', 'grid_cpu_pct', 'machine_cpu_pct', 'machine_cpu_last60_pct', 'nav_rss_mb', 'mem_available_mb_min',
           'control_miss_pct', 'command_interval_p95_s', 'local_costmap_hz', 'scan_loss_pct', 'ate_rmse_m', 'temp_c_max', 'freq_khz_min',
           'real_time_factor', 'goals', 'goals_reached', 'goals_first_try', 'drive_s', 'off_path_p95_m', 'goal_error_max_m', 'wall_min_m',
           'contact', 'halts', 'monitor_actions', 'path_answer_ms_max', 'box_result', 'box_gap_min_m', 'box_forgotten_s', 'box_open_s', 'box_extra_tries', 'failed_attempts', 'changes', 'lua', 'finished']


def rows():
    out = []
    runs = {p.name.split('.')[0] for p in RESULTS.glob('*.json')}
    for run in sorted(runs):
        stack, drive = load(RESULTS / f'{run}.stack.json') or {}, load(RESULTS / f'{run}.drive.json') or {}
        failures = [load(p)['status'] for p in sorted(RESULTS.glob(f'{run}.*.failed*.json'))]
        if not stack and not drive:
            out.append({'run': run, 'status': failures[-1], 'failed_attempts': len(failures)})
            continue
        cpu, box = stack.get('cpu_pct', {}), drive.get('box') or {}
        row = {**{k: v for part in (stack, drive) for k, v in part.items() if k in COLUMNS},
               'id': stack.get('id'), 'kind': (re.search(r'_([RPL])_(?:r\d+|[a-z]+_s\d+)$', run) or [None] * 2)[1], 'changes': json.dumps(stack.get('changes')),
               'status': 'incomplete' if not stack or not (drive or stack.get('bag')) else drive.get('status', stack['status']),
               'nav_cpu_pct': cpu.get('nav'), 'slam_cpu_pct': cpu.get('slam'), 'grid_cpu_pct': cpu.get('grid'), 'machine_cpu_pct': cpu.get('machine'),
               'nav_cpu_idle_pct': stack.get('cpu_pct_idle', {}).get('nav'), 'nav_cpu_driving_pct': stack.get('cpu_pct_driving', {}).get('nav'),
               'machine_cpu_last60_pct': stack.get('cpu_pct_last60', {}).get('machine'), 'nav_rss_mb': stack.get('nav_rss_mb_max'),
               'box_result': box.get('result'), 'box_gap_min_m': box.get('gap_min_m'), 'box_forgotten_s': box.get('forgotten_s'),
               'failed_attempts': len(failures)}
        if box:
            row.update(box_open_s=open_again(run, box), box_extra_tries=len(drive['records']) - drive['goals'])
        if stack and drive:
            row['ate_rmse_m'] = position_error(run)
        out.append(row)
    return out


def detour_ends(times, lengths, straight, gone, wait=180):
    """Seconds after the box was gone until no plan makes a detour any more; None if the last one still does."""
    after = [(t - gone, length > 1.5 * straight) for t, length in zip(times, lengths) if gone < t <= gone + wait]
    if not after or after[-1][1]:
        return None
    return float(next((after[i + 1][0] for i in range(len(after) - 2, -1, -1) if after[i][1]), after[0][0]))


def open_again(run, box):
    data = np.load(RESULTS / f'{run}.drive.npz')
    paths = [data[f'plan_{i}'] for i in range(len(data['plan_times']))]
    robot = data['track'][min(np.searchsorted(data['track'][:, 0], box['gone']), len(data['track']) - 1), 1:3]
    goal = next((p[-1] for t, p in zip(data['plan_times'], paths) if t > box['gone'] and len(p)), None)
    if goal is None:
        return None
    same = [(t, np.linalg.norm(np.diff(p, axis=0), axis=1).sum()) for t, p in zip(data['plan_times'], paths)
            if len(p) > 1 and np.linalg.norm(p[-1] - goal) < 0.3]  # not the plans to the next goal
    return detour_ends(*zip(*same), np.linalg.norm(goal - robot), box['gone'])


def position_error(run):
    sys.path.insert(0, str(ROOT.parent / 'carto_bench'))
    from run import accuracy
    poses, track = (np.load(RESULTS / f'{run}.{part}.npz')[key] for part, key in (('stack', 'poses'), ('drive', 'track')))
    return accuracy(poses, track, (0.0, 0.0))['ate_rmse_m'] if len(poses) else None


def ledger():
    table = rows()
    with open(RESULTS / 'results.csv', 'w', newline='') as f:
        writer = csv.DictWriter(f, COLUMNS, extrasaction='ignore')
        writer.writeheader()
        writer.writerows({k: round(v, 4) if isinstance(v, float) else v for k, v in row.items()} for row in table)
    print(f'results/results.csv: {len(table)} runs')
    return table


def judge(table, base, name):
    """Reasons why the drives of `name` are not acceptable; an empty list is a pass."""
    def of(who, box):
        return [r for r in table if r.get('id') == who and r.get('kind') == 'P' and r['status'] == 'ok' and r['course'] == ('box' if box else 'forward')]
    normal, crash, normal0, crash0 = of(name, False), of(name, True), of(base, False), of(base, True)

    def mean(part, key):
        return float(np.mean([r[key] for r in part]))
    why = []
    if not normal or not normal0:
        return ['no drives to compare']
    if any(r['goals_reached'] < r['goals'] for r in normal):
        why.append('a goal was not reached')
    if crash and crash0 and mean(crash, 'goals_reached') < mean(crash0, 'goals_reached'):
        why.append('went on less often after the box was gone')
    if any(r['contact'] for r in normal + crash):
        why.append('touched a wall')
    if any(r['box_gap_min_m'] is None for r in crash):
        why.append('the box never appeared')
    elif any(r['box_gap_min_m'] <= 0 for r in crash):
        why.append('touched the box')
    elif crash and crash0 and mean(crash, 'box_gap_min_m') < mean(crash0, 'box_gap_min_m') - BOX_LOSS:
        why.append(f'box gap {mean(crash, "box_gap_min_m"):.3f} m against {mean(crash0, "box_gap_min_m"):.3f}')
    if min(r['wall_min_m'] for r in normal) < WALL_MIN or mean(normal, 'wall_min_m') < mean(normal0, 'wall_min_m') - WALL_LOSS:
        why.append(f'wall gap {min(r["wall_min_m"] for r in normal):.3f} m, mean {mean(normal, "wall_min_m"):.3f} against {mean(normal0, "wall_min_m"):.3f}')
    for key, loss in (('off_path_p95_m', PATH_LOSS), ('goal_error_max_m', GOAL_LOSS)):
        if any(r[key] is None for r in normal):
            why.append(f'{key} is missing')
        elif mean(normal, key) > mean(normal0, key) + loss:
            why.append(f'{key} {mean(normal, key):.3f} against {mean(normal0, key):.3f}')
    if mean(normal, 'drive_s') > SLOWER * mean(normal0, 'drive_s'):
        why.append(f'{mean(normal, "drive_s"):.0f} s against {mean(normal0, "drive_s"):.0f}')
    return why


def test():
    good = {'id': 'A', 'kind': 'P', 'status': 'ok', 'course': 'forward', 'goals': 14, 'goals_reached': 14, 'contact': False, 'wall_min_m': 0.08,
            'off_path_p95_m': 0.02, 'goal_error_max_m': 0.05, 'drive_s': 180, 'box_gap_min_m': None}
    box = {**good, 'course': 'box', 'box_gap_min_m': 0.2}
    for change, reason in (({}, None), ({'goals_reached': 13}, 'goal was not'), ({'contact': True}, 'wall'), ({'wall_min_m': 0.04}, 'wall gap'),
                           ({'wall_min_m': 0.055}, 'wall gap'), ({'off_path_p95_m': 0.041}, 'off_path'), ({'drive_s': 190}, 's against')):
        why = judge([good, box, {**good, 'id': 'B', **change}, {**box, 'id': 'B'}], 'A', 'B')
        assert (why == []) if reason is None else any(reason in w for w in why), (change, why)
    for gap, reason in ((0.0, 'touched the box'), (0.16, 'box gap'), (0.18, None)):
        why = judge([good, box, {**good, 'id': 'B'}, {**box, 'id': 'B', 'box_gap_min_m': gap}], 'A', 'B')
        assert (why == []) if reason is None else any(reason in w for w in why), (gap, why)
    assert judge([good], 'A', 'B') == ['no drives to compare']
    assert detour_ends([5, 11, 12, 13, 14], [1, 5, 1, 5, 1], 0.8, 10) == 4 and detour_ends([11, 12], [1, 5], 0.8, 10) is None
    assert detour_ends([11, 12], [1, 1], 0.8, 10) == 1
    with tempfile.TemporaryDirectory() as shm:
        for name, size in (('fastdds_port7020', 0), ('sem.fastdds_port7020_mutex', 32), ('fastdds_port7021', 9), ('fastdds_port7021_el', 0)):
            Path(shm, name).write_bytes(b' ' * size)
        assert broken_ports(shm) == [] and broken_ports(shm, -1) == ['fastdds_port7020']  # a new file may still be filled
        assert sorted(p.name for p in Path(shm).iterdir()) == ['fastdds_port7021', 'fastdds_port7021_el']
        for port, free in ((7022, 0), (7023, 1)):
            Path(shm, f'fastdds_port{port}').write_bytes(b' ' * 9)
            Path(shm, f'sem.fastdds_port{port}_mutex').write_bytes(free.to_bytes(4, 'little') + bytes(28))
        assert broken_ports(shm) == ['fastdds_port7022'] and Path(shm, 'sem.fastdds_port7023_mutex').exists() and not Path(shm, 'fastdds_port7022').exists()
    print('ok')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('what', choices=['p', 'r', 'l-pi', 'l-pc', 'ledger', 'judge', 'test'])
    p.add_argument('ids', nargs='*')
    p.add_argument('--seeds', default='21,22,23')
    p.add_argument('--courses', default='forward')
    p.add_argument('--idle', type=float, default=0, help='seconds to stand still before the first goal')
    p.add_argument('--repeat', type=int, default=2)
    p.add_argument('--batch', help='a JSON list of drives with their own options, see drives()')
    p.add_argument('--jobs', type=int, default=10)
    p.add_argument('--bag', default=str(ROOT.parent / 'carto_bench/bags/arena_tune'))
    p.add_argument('--lua')
    p.add_argument('--tag', help='repeat a run under another name, for example to compare --jobs 1 and 2; judge ignores it')
    p.add_argument('--push', action='store_true', help='box course: send the goal again at once and every 2 s for up to 180 s, as a fleet manager does, instead of waiting for a free path')
    p.add_argument('--blink', type=int, default=0, help='box course: after the stop, take the box away and put it back N times, and time how long the global map still plans around it')
    p.add_argument('--push-wait', type=float, default=0, help='with --push: seconds between taking the box away and the next goal')
    p.add_argument('--hold', type=float, default=0, help='box course: take the box away N s after it appeared while the goal is still active; does Nav2 get there by itself?')
    p.add_argument('--stay', action='store_true', help='boxes course: the second box stands there from the start and is never taken away')
    p.add_argument('--kick', type=float, default=0, help='forward course: turn the pose of AMCL by N degrees before the four narrow legs')
    p.add_argument('--fake', action='store_true', help='without Gazebo, only to test the tools')
    args = p.parse_args()
    if args.what == 'test':
        return test()
    if args.what in ('ledger', 'judge'):
        table = ledger()
        for name in args.ids[1:]:
            why = judge(table, args.ids[0], name)
            print(f'{name}: ' + ('PASS' if not why else 'FAIL, ' + '; '.join(why)))
        return None
    RESULTS.mkdir(exist_ok=True)
    for name in args.ids or sorted({part['id'] for part in json.loads(Path(args.batch).read_text())}):
        check_config(name, args.what in ('r', 'l-pi'))
    failed = run_p(args) if args.what == 'p' else run_r(args) if args.what == 'r' else run_l(args, args.what == 'l-pi')
    print('failed:', failed or 'none')
    raise SystemExit(bool(failed))


if __name__ == '__main__':
    main()
