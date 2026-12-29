#!/usr/bin/env python3
"""How each variant arrives: degrees turned within 15 cm of the goal over time, and where it stops.   cmp_fig.py OUT.png COURSES SEEDS 'TITLE=V' ..."""
import glob, json, sys
import numpy as np
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
import lab
out, courses, seeds, *panels = sys.argv[1:]
plt.rcParams.update({'font.family': 'Noto Sans CJK JP', 'font.size': 12, 'axes.spines.top': False, 'axes.spines.right': False, 'axes.edgecolor': '#c3c2b7', 'axes.unicode_minus': False})
INK, SOFT, BLUE = '#0b0b0b', '#52514e', '#2a78d6'
fig, ax = plt.subplots(2, len(panels), figsize=(3.6 * len(panels), 7), facecolor='#fcfcfb', gridspec_kw=dict(height_ratios=[1, 1]))
for col, panel in enumerate(panels):
    title, variant = panel.rsplit('=', 1); a, b = ax[:, col]; turned, errors = [], []
    for course in courses.split(','):
        for seed in seeds.split(','):
            d = json.load(open(f'out/{variant}_{course}_{seed}.json')); track = np.load(f'out/{variant}_{course}_{seed}.npz')['track']
            for r, goal in zip(d['records'], lab.COURSES[course]):
                if r['status'] != 'ok': continue
                part = track[(track[:, 0] >= r['began']) & (track[:, 0] <= r['ended'])]
                near = part[np.linalg.norm(part[:, 1:3] - goal[:2], axis=1) < .15]
                turn = np.degrees(np.abs(np.diff(np.unwrap(near[:, 3]), prepend=near[0, 3]))).cumsum()
                a.plot(near[:, 0] - near[0, 0], turn, color=BLUE, lw=1.3, alpha=.45); a.plot(near[-1, 0] - near[0, 0], turn[-1], 'o', color=BLUE, ms=5, mec='#fcfcfb', mew=1)
                c, s = np.cos(goal[2]), np.sin(goal[2]); e = (part[-1, 1:3] - goal[:2]) * 100
                b.plot(s * e[0] - c * e[1], c * e[0] + s * e[1], 'o', color=BLUE, ms=8, alpha=.75, mec='#fcfcfb', mew=1); turned.append(turn[-1]); errors.append(np.hypot(*e))
    a.set(xlim=(0, 22), ylim=(0, 1000), xlabel='목표 15 cm 안에 들어온 뒤 (초)'); a.grid(axis='y', color='#e1e0d9', lw=.8); a.set_axisbelow(True); a.tick_params(colors=SOFT, length=0)
    a.set_title(f'{title}\n', color=INK, fontweight='bold', fontsize=14); a.text(.5, 1.03, f'중앙값 {np.median(turned):.0f}도', transform=a.transAxes, ha='center', color=SOFT)
    for radius in (5, 10): b.add_patch(plt.Circle((0, 0), radius, fill=False, color='#c3c2b7', lw=1)); b.text(0, -radius - .3, f'{radius} cm', ha='center', va='top', color=SOFT, fontsize=10)
    b.plot(0, 0, '+', color=INK, ms=12, mew=1.6); b.annotate('', (0, 4), (0, 0), arrowprops=dict(arrowstyle='->', color=INK, lw=1.4))
    b.set(xlim=(-13.5, 13.5), ylim=(-13.5, 13.5), aspect='equal'); b.axis('off'); b.set_title(f'평균 오차 {np.mean(errors):.1f} cm', color=SOFT, fontsize=12)
    if col: a.set_yticklabels([])
ax[0, 0].set_ylabel('돈 각도를 모두 더한 값 (도)', color=INK); fig.text(.008, .24, '멈춘 위치\n(+가 목표,\n화살표가\n목표 방향)', color=INK, va='center')
fig.tight_layout(rect=(.055, 0, 1, 1)); fig.savefig(out, dpi=130)
