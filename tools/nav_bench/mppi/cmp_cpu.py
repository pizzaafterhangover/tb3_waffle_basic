#!/usr/bin/env python3
"""CPU of the Pi while driving, per variant, from the drives of lab.py --pi.   cmp_cpu.py COURSE SEEDS V1 V2 ..."""
import json, sys
import numpy as np
course, seeds, *variants = sys.argv[1:]
for v in variants:
    whole, nodes, start, temp = [], {}, [], []
    for s in seeds.split(','):
        try: d = json.load(open(f'out/{v}_{course}_{s}_pi.json'))
        except FileNotFoundError: continue
        rows = [l.split() for l in open(f'out/{v}_{course}_{s}_pi.cpu')]
        rows = [(float(r[0]), {k: float(x) for k, x in (p.split('=') for p in r[1:])}) for r in rows]
        # both clocks are wall clocks; the legs are cut by the PC's, so the two must agree to a second or so
        drive = [x for t, x in rows if any(r['began'] <= t <= r['ended'] for r in d['records'])]; assert len(drive) > 40, (v, s, len(drive))
        whole += [x['all'] for x in drive]; temp += [x['temp'] for x in drive]; start.append(max(x['all'] for t, x in rows if t < d['records'][0]['began']))
        for x in drive:
            for k, n in x.items():
                if k not in ('all', 'temp', 'mhz'): nodes.setdefault(k, []).append(n)
        t = np.load(f'out/{v}_{course}_{s}_pi.npz'); g = np.diff(t['smooth_times'] if 'smooth_0' in t.files else t['plan_times']); g = g[g < 1]
        print(f"{v} {s}: {d['status']} {d['reached']}/{d['goals']} {d['seconds']:.0f}s | CPU 전체 {np.mean([x['all'] for x in drive]):.1f}% | 놓친 주기 {d['control_misses']} | 새 경로 {np.median(g):.2f}s 95% {np.percentile(g, 95):.2f} | 벽 {100 * d['wall_min']:.1f}cm")
    if whole:
        print(f"== {v}: Pi 전체 평균 {np.mean(whole):.1f}% 95% {np.percentile(whole, 95):.0f} 최대 {max(whole):.0f} | 켜질 때 최대 {max(start):.0f} | {max(temp):.0f}도 | 코어 하나 기준 " + ' '.join(f'{k}={np.mean(n):.1f}' for k, n in sorted(nodes.items(), key=lambda x: -np.mean(x[1])) if np.mean(n) > .5) + '\n')
