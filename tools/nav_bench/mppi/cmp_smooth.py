#!/usr/bin/env python3
"""Path smoother off against on: shape of the path the controller gets, how well it is followed, how often it comes.   cmp_smooth.py OUT.png SEEDS COURSES 'TITLE=V' ..."""
import json, sys
import numpy as np
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
import lab

out, seeds, courses, *panels = sys.argv[1:]


def even(path, step=.05):  # points every 5 cm, so paths with different spacing can be compared
    s = np.r_[0, np.linalg.norm(np.diff(path, axis=0), axis=1).cumsum()]
    at = np.arange(0, s[-1], step)
    return np.c_[np.interp(at, s, path[:, 0]), np.interp(at, s, path[:, 1])]


def bend(path):  # degrees the path turns per metre
    p = even(path); d = np.diff(p, axis=0); a = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
    return np.degrees(np.abs(np.diff(a)).sum()) / (.05 * len(d)), np.degrees(np.abs(np.diff(a)).max())


def dist(points, line):
    a, b = line[:-1], line[1:]; ab = b - a
    t = np.clip(((points[:, None] - a) * ab).sum(2) / np.maximum((ab ** 2).sum(1), 1e-12), 0, 1)
    return np.linalg.norm(points[:, None] - (a + t[..., None] * ab), axis=2).min(1)


assert abs(bend(np.c_[np.linspace(0, 1, 50), np.zeros(50)])[0]) < 1e-6 and 80 < bend(np.array([(0, 0), (.5, 0), (.5, .5)]))[0] < 110
picture = {}
for panel in panels:
    title, v = panel.rsplit('=', 1); rows = {k: [] for k in 'bend sharp gap track driven zigzag seconds'.split()}
    for course in courses.split(','):
        for seed in seeds.split(','):
            d = json.load(open(f'out/{v}_{course}_{seed}.json')); z = np.load(f'out/{v}_{course}_{seed}.npz'); kind = 'smooth' if 'smooth_0' in z.files else 'plan'
            t = z[f'{kind}_times']; track = z['track']; paths = [z[f'{kind}_{i}'] for i in range(len(t))]
            for r in d['records']:
                k = [i for i in np.flatnonzero((t >= r['began']) & (t <= r['ended'])) if len(paths[i]) > 3 and np.linalg.norm(np.diff(paths[i], axis=0), axis=1).sum() > .6]
                if len(k) < 3: continue
                b = np.array([bend(paths[i]) for i in k[::3]]); rows['bend'].append(b[:, 0].mean()); rows['sharp'].append(np.median(b[:, 1])); rows['gap'] += list(np.diff(t[k]))
                for i in k[::3]:
                    part = track[(track[:, 0] >= t[i]) & (track[:, 0] <= min(t[i] + 2, r['ended']))][::10, 1:3]
                    if len(part): rows['track'].append(dist(part, paths[i]).max())
                rows['driven'].append(r['driven']); rows['zigzag'].append(r['zigzag']); rows['seconds'].append(r['seconds'])
                if course == 'six_r' and seed == seeds.split(',')[0] and r['goal'] in ('six_r2', 'six_r4'): picture.setdefault(title, []).append((paths[k[0]], track[(track[:, 0] >= r['began']) & (track[:, 0] <= r['ended'])][:, 1:3]))
    m = {k: np.array(x) for k, x in rows.items() if x}
    print(f"{title:20s} 경로가 꺾이는 정도 {m['bend'].mean():4.0f}도/m, 가장 급한 꺾임 {np.median(m['sharp']):3.0f}도 | 새 경로 간격 {np.median(m['gap']):.2f}s 95% {np.percentile(m['gap'], 95):.2f} | 2초 뒤 경로에서 벗어남 중앙값 {100 * np.median(m['track']):.1f}cm 95% {100 * np.percentile(m['track'], 95):.1f} | 방향 바꿈 {m['zigzag'].mean():.2f}회/m | {m['seconds'].mean():.1f}s, {m['driven'].mean():.2f}m")

# the path at the start of legs 2 and 4 on the map, with the way driven after it
import yaml
from PIL import Image
info = yaml.safe_load(lab.REAL_MAP.read_text()); wall = np.array(Image.open(lab.REAL_MAP.with_name(info['image'])).convert('L')) < 90
ys, xs = np.nonzero(wall); x0, y0 = info['origin'][:2]; r = info['resolution']
plt.rcParams.update({'font.family': 'Noto Sans CJK JP', 'font.size': 12})
fig, ax = plt.subplots(1, len(panels), figsize=(5.2 * len(panels), 5), facecolor='#fcfcfb')
for a, (title, legs) in zip(np.atleast_1d(ax), picture.items()):
    a.scatter(x0 + (xs + .5) * r, y0 + (wall.shape[0] - ys - .5) * r, s=4, marker='s', color='#898781', lw=0)
    for i, (path, way) in enumerate(legs):
        a.plot(*way.T, color='#2a78d6', lw=5, alpha=.35, solid_capstyle='round', label='실제로 간 길' if not i else None); a.plot(*path.T, color='#0b0b0b', lw=1.4, label='컨트롤러가 받은 경로' if not i else None)
    a.set_aspect('equal'); a.axis('off'); a.set_title(title, fontweight='bold', color='#0b0b0b')
np.atleast_1d(ax)[0].legend(loc='upper center', bbox_to_anchor=(.5, 0), ncol=2, frameon=False); fig.tight_layout(); fig.savefig(out, dpi=130)
