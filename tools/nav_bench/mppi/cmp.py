#!/usr/bin/env python3
"""Arrival at the goal, variant against variant, over the drives of lab.py on the final scene.   cmp.py [--seeds 11,12,13] V1 V2 ..."""
import glob, json, re, sys
import numpy as np
import lab

args = sys.argv[1:]
seeds = None
if args[0] == '--seeds': seeds, args = set(args[1].split(',')), args[2:]


def legs(variant, course):
    """One dict per leg to a numbered goal: result, seconds, wall, stop error, and what happened within 15 cm of the goal."""
    out = []
    for f in sorted(glob.glob(f'out/{variant}_{course}_*.json')):
        m = re.fullmatch(rf'{variant}_{course}_(\d+)', f[4:-5])
        if not m or seeds and m[1] not in seeds: continue
        d, track = json.load(open(f)), np.load(f[:-4] + 'npz')['track']
        assert d['status'] == 'ok', f
        t, xy, yaw = track[:, 0], track[:, 1:3], np.unwrap(track[:, 3])
        for r in d['records']:
            if not re.search(r'\d$', r['goal']): continue
            goal = lab.COURSES[course][int(re.search(r'\d+$', r['goal'])[0]) - 1]
            near = (t >= r['began']) & (t <= r['ended']) & (np.linalg.norm(xy - goal[:2], axis=1) < .15)
            out.append(dict(r, seed=f, turned=float(np.degrees(np.abs(np.diff(yaw[near])).sum())), near_s=float(np.ptp(t[near])) if near.any() else 0.0, misses=d['control_misses']))
    return out


def line(name, r):
    if not r: return
    good = [k for k in r if k['status'] == 'ok']; col = lambda key, rows=r: np.array([k[key] for k in rows], float)
    print(f"{name:14s} 도착 {len(good):3d}/{len(r):3d} | 돈 각도 중앙값 {np.median(col('turned')):4.0f} 90% {np.percentile(col('turned'), 90):4.0f} | 목표 앞 {np.median(col('near_s')):4.1f}s 90% {np.percentile(col('near_s'), 90):4.1f} 15초 넘음 {(col('near_s') > 15).sum():2d}"
          f" | 구간 {np.mean(col('seconds')):5.1f}s | 오차 {100 * np.mean(col('error_m', good)):4.1f} 최대 {100 * max(col('error_m', good)):4.1f}cm {np.mean(col('error_deg', good)):3.1f}도 최대 {max(col('error_deg', good)):3.1f} | 벽 최소 {100 * min(col('wall_min')):4.1f}cm 3cm 밑 {(col('wall_min') < .03).sum()} | 놓친 주기 {sum({k['seed']: k['misses'] for k in r}.values())}")


for course in ('six_r', 'six_s', 'nook_r', 'nook_s', 'loop', 'home'):
    print(f'\n{course}'); [line(v, legs(v, course)) for v in args]
print('\n전부'); [line(v, sum((legs(v, c) for c in ('six_r', 'six_s', 'nook_r', 'nook_s', 'loop', 'home')), [])) for v in args]
