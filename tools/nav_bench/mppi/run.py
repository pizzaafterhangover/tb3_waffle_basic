#!/usr/bin/env python3
"""Runs many drives of lab.py side by side; finished ones are skipped.   run.py V1,V2,... SEEDS [--course loop,wall] [--lanes 8] [--legs N]
Each lane has two cores and a domain of its own; cores 0-3 stay free for the user. The order is random but repeatable."""
import argparse, json, queue, random, subprocess, sys, threading, time
from pathlib import Path
HERE = Path(__file__).resolve().parent
p = argparse.ArgumentParser()
p.add_argument('variants'); p.add_argument('seeds'); p.add_argument('--course', default='loop'); p.add_argument('--lanes', type=int, default=8); p.add_argument('--legs'); p.add_argument('--first', type=int, default=0); p.add_argument('--arm', action='store_true'); p.add_argument('--norear', action='store_true'); p.add_argument('--follow', action='store_true')
args = p.parse_args(); more = ['--arm'] * args.arm + ['--norear'] * args.norear + ['--follow'] * args.follow; tail = '_arm' * args.arm + '_norear' * args.norear + '_follow' * args.follow
jobs = [(v, s, c) for v in args.variants.split(',') for s in args.seeds.split(',') for c in args.course.split(',') if not (HERE / f'out/{v}_{c}_{s}{tail}.json').exists()]
random.Random(0).shuffle(jobs)
todo = queue.Queue(); [todo.put(j) for j in jobs]


def lane(i):
    time.sleep(i - args.first)
    while True:
        try: v, s, c = todo.get_nowait()
        except queue.Empty: return
        for attempt in range(3):
            with open(HERE / f'out/{v}_{c}_{s}{tail}.txt', 'w') as f:
                r = subprocess.run([sys.executable, HERE / 'lab.py', v, s, '--course', c, '--domain', str(81 + i), '--cores', f'{4 + 2 * i},{5 + 2 * i}', *more, *(['--legs', args.legs] if args.legs else [])], stdout=f, stderr=f)
            if not r.returncode: break
        print(time.strftime('%H:%M:%S'), v, c, s, 'ok' if not r.returncode else 'FAILED', flush=True)


threads = [threading.Thread(target=lane, args=(i,)) for i in range(args.first, args.first + args.lanes)]
[t.start() for t in threads]; [t.join() for t in threads]
