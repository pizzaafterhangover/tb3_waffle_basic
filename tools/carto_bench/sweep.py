"""Run experiments.json in Docker, three at a time, and rebuild the results/results.csv ledger.

usage: sweep.py [ID ...] [--repeat N] [--bag NAME] [--duration SEC] | sweep.py --ledger
Finished runs are skipped, so it can be stopped and resumed. JSON files copied from the Pi join the ledger.
"""
import argparse
import csv
import hashlib
import json
import os
import queue
import random
import subprocess
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CORES = ['8-11', '12-15', '16-19']  # equal E-cores, so parallel runs stay comparable
COLUMNS = {
    'status': ('status',), 'config': ('config',), 'host': ('host',), 'bag': ('bag',), 'duration': ('duration',), 'changes': ('changes',),
    'grid_period_s': ('grid_period_s',),
    'slam_cpu_s': ('cpu_s', 'slam'), 'grid_cpu_s': ('cpu_s', 'grid'),
    'slam_cpu_pct': ('cpu_percent_of_one_core', 'slam'), 'slam_peak_rss_mb': ('peak_rss_mb', 'slam'),
    'machine_cpu_pct': ('machine_cpu_percent',), 'scan_loss_pct': ('scan_loss_percent',),
    'foreground_load_p95': ('foreground_load_p95',), 'queue_at_end': ('queue_at_end',), 'drain_s': ('drain_s',), 'queue_max': ('metrics', 'work_queue_size', 'max'),
    'temp_c_max': ('temp_c_max',), 'freq_khz_min': ('freq_khz_min',), 'governor': ('governor',), 'undervolt_seen': ('undervolt_seen',),
    'ate_rmse_m': ('accuracy', 'ate_rmse_m'), 'ate_max_m': ('accuracy', 'ate_max_m'),
    'rpe_1m_m': ('accuracy', 'rpe_1m_m'), 'rpe_1m_deg': ('accuracy', 'rpe_1m_deg'), 'nodes': ('accuracy', 'nodes'),
    'end_to_start_m': ('end_to_start_m',), 'end_to_start_deg': ('end_to_start_deg',), 'occupied_to_free': ('occupied_to_free',), 'config_sha256': ('config_sha256',), 'finished': ('finished',),
}


def make_config(name, spec):
    base = (ROOT / 'configs/E0.lua').read_text()
    if name == 'E0':
        return
    head, found, tail = base.rpartition('return options')
    assert found and not tail.strip(), 'E0.lua must end with "return options"'
    (ROOT / f'configs/{name}.lua').write_text(
        head + '-- overrides\n' + ''.join(line + '\n' for line in spec.get('lua', [])) + 'return options\n')


def ledger():
    rows = []
    for path in sorted((ROOT / 'results').glob('*.json')):
        data = json.loads(path.read_text())
        row = {'run': path.stem}
        for column, keys in COLUMNS.items():
            value = data
            for key in keys:
                value = value.get(key) if isinstance(value, dict) else None
            row[column] = '; '.join(value) if isinstance(value, list) else round(value, 4) if isinstance(value, float) else value
        rows.append(row)
    with open(ROOT / 'results/results.csv', 'w', newline='') as f:
        writer = csv.DictWriter(f, ['run', *COLUMNS])
        writer.writeheader()
        writer.writerows(rows)
    print(f'results/results.csv: {len(rows)} runs')


def worker(cores, jobs, args, failed):
    while True:
        try:
            run, name, spec = jobs.get_nowait()
        except queue.Empty:
            return
        cmd = ['docker', 'run', '--rm', '--network', 'none', '--memory=3700m', '--memory-swap=3700m',
               f'--cpuset-cpus={cores}', '--user', f'{os.getuid()}:{os.getgid()}', '-e', 'HOME=/tmp',
               '-e', 'BENCH_HOST=docker', '-v', f'{ROOT}:/bench', 'carto-bench:lyrical',
               'bash', '-c', 'source /opt/ros/lyrical/setup.bash; source /carto_ws/install/setup.bash; exec python3 "$@"',
               '-', '/bench/run.py', f'/bench/configs/{name}.lua', f'/bench/bags/{args.bag}', f'/bench/results/{run}.json',
               '--grid-period', str(spec.get('grid_period', 1.0))]
        if args.duration:
            cmd += ['--duration', str(args.duration)]
        done = subprocess.run(cmd, capture_output=True, text=True)
        print(run, 'ok' if done.returncode == 0 else 'FAILED\n' + done.stderr[-1500:], flush=True)
        if done.returncode:
            failed.append(run)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('ids', nargs='*')
    p.add_argument('--repeat', type=int, default=1)
    p.add_argument('--bag', default='arena_tune')
    p.add_argument('--duration', type=float)
    p.add_argument('--with-e0', action='store_true', help='add one fresh baseline run to detect drift')
    p.add_argument('--ledger', action='store_true')
    args = p.parse_args()
    failed = []
    if not args.ledger:
        specs = json.loads((ROOT / 'experiments.json').read_text())
        names = args.ids or list(specs)
        jobs = queue.Queue()
        if args.with_e0:
            n = 1
            while (ROOT / f'results/E0_{args.bag}_docker_r{n}.json').exists():
                n += 1
            jobs.put((f'E0_{args.bag}_docker_r{n}', 'E0', specs['E0']))
        for repeat in range(1, args.repeat + 1):
            for name in random.sample(names, len(names)):  # random order, so slow drift is not mistaken for an effect
                make_config(name, specs[name])
                part = f'-{args.duration:g}s' if args.duration else ''
                run = f'{name}_{args.bag}{part}_docker_r{repeat}'
                done = ROOT / f'results/{run}.json'
                if not done.exists():
                    jobs.put((run, name, specs[name]))
                elif json.loads(done.read_text())['config_sha256'] != hashlib.sha256(
                        (ROOT / f'configs/{name}.lua').read_bytes()).hexdigest():
                    raise SystemExit(f'{run} was run with different parameters. Give the new experiment a new ID.')
        threads = [threading.Thread(target=worker, args=(c, jobs, args, failed)) for c in CORES]
        [t.start() for t in threads]
        [t.join() for t in threads]
    ledger()
    raise SystemExit(bool(failed))


if __name__ == '__main__':
    main()
