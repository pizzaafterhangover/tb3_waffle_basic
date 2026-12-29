#!/usr/bin/env python3
"""Pictures of the report.   figs.py tracks FILE.png COURSE 'TITLE=VARIANT[,..]' ...  |  figs.py bars FILE.png FINAL  |  figs.py pi FILE.png 'TITLE=DRIVE' ..."""
import collections, glob, json, math, re, sys, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
import lab, yaml
from PIL import Image
plt.rcParams.update({'font.family': 'Noto Sans CJK JP', 'font.size': 11, 'axes.unicode_minus': False})
INK, SUB, BLUE, RED, GRAY, LIGHT = '#191919', '#666666', '#257de0', '#d9363e', '#9a9a9a', '#e4e4e4'


def walls(course):
    p = {'_r': lab.REAL_MAP, '_s': lab.REAL_MAP}.get(course[-2:], lab.PACKAGE / 'map/my_map2.yaml')
    m = yaml.safe_load(open(p)); a = np.flipud(np.array(Image.open(p.parent / m['image']).convert('L')))
    j, i = np.where(a < 90)
    return np.c_[m['origin'][0] + (i + .5) * m['resolution'], m['origin'][1] + (j + .5) * m['resolution']]


def drives(variant, course):
    return [(json.load(open(f)), np.load(f[:-4] + 'npz')) for f in sorted(glob.glob(f'out/{variant}_{course}_[0-9]*.json')) if re.fullmatch(rf'{variant}_{course}_\d+', f[4:-5])]


def tracks(out, course, *panels):
    W, goals = walls(course), lab.COURSES[course]
    fig, axes = plt.subplots(1, len(panels), figsize=(5.6 * len(panels), 7.2), dpi=110, squeeze=False)
    for ax, panel in zip(axes[0], panels):
        title, variant = panel.split('=')
        ax.scatter(*W.T, marker='s', s=3, c=INK, lw=0)
        ds, good, all_ = drives(variant, course), collections.Counter(), collections.Counter()
        for d, z in ds:
            t = z['track']
            for r in d['records']:
                if r['goal'] in ('box', 'person'): continue
                k = int(re.search(r'\d+$', r['goal']).group()); all_[k] += 1; good[k] += r['status'] == 'ok'
                q = t[(t[:, 0] >= r['began']) & (t[:, 0] <= r['ended'])]
                ax.plot(q[:, 1], q[:, 2], c=BLUE if r['status'] == 'ok' else RED, lw=1.3, alpha=.75, zorder=3 if r['status'] == 'ok' else 4)
                if r['status'] != 'ok': ax.scatter(*q[-1, 1:3], marker='x', s=70, c=RED, lw=2.4, zorder=6)
        seen = collections.defaultdict(list)
        for k, g in enumerate(goals, 1): seen[round(g[0], 1), round(g[1], 1)].append(k)
        for ks in seen.values():
            x, y, a = goals[ks[0] - 1]
            ax.annotate('', (x + .22 * math.cos(a), y + .22 * math.sin(a)), (x, y), arrowprops=dict(arrowstyle='-|>', color=INK, lw=1.3), zorder=5)
            ax.text(x, y, ','.join(map(str, ks)), fontsize=9, weight='bold', ha='center', va='center', color='white', zorder=7, bbox=dict(boxstyle='circle,pad=.25', fc=INK, ec='white', lw=1))
        n, N = sum(good.values()), len(ds) * len(goals)
        ax.set_title(f'{title}\n도착 {n} / {N}', loc='left', fontsize=14, color=INK, weight='bold'); ax.set_aspect('equal'); ax.axis('off')
    fig.text(.01, .01, '파랑: 도착한 구간   빨강: 실패한 구간 (× 멈춘 곳)   검정 번호: 목표와 방향', color=SUB, fontsize=11)
    fig.subplots_adjust(left=.01, right=.99, top=.88, bottom=.05, wspace=.04); fig.savefig(out, bbox_inches='tight'); plt.close(fig)


def bars(out, final, *names):
    import subprocess
    rows = []
    for line in subprocess.run([sys.executable, 'table.py', '*_loop_[0-9]'], capture_output=True, text=True).stdout.splitlines():
        m = re.match(r'(\w+)_loop\s+(\d+)회 도착\s+(\d+)/\s*(\d+)', line); rows.append((m[1], int(m[3]), int(m[4])))
    rows = [r for r in rows if r[2] >= 18 or r[0] == final][::-1]
    label = dict(n.split('=', 1) for n in names)
    fig, ax = plt.subplots(figsize=(11, .27 * len(rows) + 1.4), dpi=110)
    ax.barh(range(len(rows)), [100 * a / b for _, a, b in rows], height=.66, color=[BLUE if v == final else GRAY for v, _, _ in rows])
    for i, (v, a, b) in enumerate(rows): ax.text(100 * a / b + 1, i, f'{a}/{b}', va='center', fontsize=9, color=INK, weight='bold' if v == final else 'normal')
    ax.set_yticks(range(len(rows)), [f'{label.get(v, "")}  {v}'.strip() for v, _, _ in rows], fontsize=9); ax.set_xlim(0, 112); ax.set_xticks([]); ax.tick_params(length=0); [s.set_visible(False) for s in ax.spines.values()]
    ax.set_title('목표에 도착한 비율 (9곳 경로, 시뮬레이션)', loc='left', fontsize=14, weight='bold', color=INK); fig.tight_layout(); fig.savefig(out, bbox_inches='tight'); plt.close(fig)


def cpu(name):
    rows = [dict(p.split('=') for p in l.split()[1:]) for l in open(f'out/{name}.cpu') if ' all=' in l][20:]  # Nav2 is still starting before that
    keys = {k for r in rows for k in r}
    return {k: np.array([float(r.get(k, 0)) for r in rows]) for k in keys}


def pi(out, *panels):
    data = [(p.split('=')[0], cpu(p.split('=')[1])) for p in panels]
    nodes = sorted({k for _, d in data for k in d if k not in ('all', 'temp', 'mhz') and max(e[k].mean() if k in e else 0 for _, e in data) > 1}, key=lambda k: data[-1][1].get(k, np.zeros(1)).mean())
    fig, ax = plt.subplots(figsize=(10, .55 * len(nodes) + 1.6), dpi=110); h = .8 / len(data)
    for i, (title, d) in enumerate(data):
        y = np.arange(len(nodes)) + .4 - h * (i + .5); v = [d[k].mean() if k in d else 0 for k in nodes]
        ax.barh(y, v, height=h * .9, color=[GRAY, BLUE][i] if len(data) == 2 else BLUE, label=f'{title}: 전체 평균 {d["all"].mean():.0f}% · 최대 {d["all"].max():.0f}%')
        for a, b in zip(y, v): ax.text(b + .4, a, f'{b:.0f}', va='center', fontsize=9, color=INK)
    ax.set_yticks(range(len(nodes)), nodes); ax.set_xticks([]); ax.tick_params(length=0); [s.set_visible(False) for s in ax.spines.values()]; ax.legend(frameon=False, loc='lower right')
    ax.set_title('Pi에서 노드마다 쓰는 CPU (코어 하나 = 100 %)', loc='left', fontsize=14, weight='bold', color=INK); fig.tight_layout(); fig.savefig(out, bbox_inches='tight'); plt.close(fig)


SCENES = [('좁은 칸 드나들기', 'nook_[rs]', None), ('6개 waypoint 전체', 'six_[rs]', None), ('그중 4번째 waypoint', 'six_[rs]', '4'), ('9곳 경로 (상자, 사람)', 'loop', None), ('출발점 복귀', 'home', None)]


def compare(out, *panels):
    """Share of goals reached and time per reached goal, for each scene."""
    names = [p.split('=') for p in panels]; colors = [GRAY, BLUE, '#0b3d78'][:len(names)]
    fig, axes = plt.subplots(1, 2, figsize=(13, 5.2), dpi=110, gridspec_kw=dict(wspace=.08)); h = .8 / len(names)
    for i, (title, v) in enumerate(names):
        for y, (_, course, leg) in enumerate(SCENES):
            r = [k for f in glob.glob(f'out/{v}_{course}_[0-9].json') for k in json.load(open(f))['records'] if re.search(r'\d$', k['goal']) and (not leg or k['goal'].endswith(leg))]
            if not r: continue
            ok = [k['seconds'] for k in r if k['status'] == 'ok']; at = y + h * (i - (len(names) - 1) / 2)
            for ax, x, text in ((axes[0], 100 * len(ok) / len(r), f'{len(ok)}/{len(r)}'), (axes[1], np.mean(ok) if ok else 0, f'{np.mean(ok):.0f}초' if ok else '도착 없음')):
                ax.barh(at, x, height=h * .88, color=colors[i], label=title if y == 0 else None)
                ax.text(x + ax_pad(ax), at, text, va='center', fontsize=10, color=INK)
    axes[0].set_xlim(0, 118); axes[1].set_xlim(0, 40)
    for ax, t in zip(axes, ('목표에 도착한 비율', '도착한 목표 하나에 걸린 시간')):
        ax.set_title(t, loc='left', fontsize=14, weight='bold', color=INK); ax.invert_yaxis(); ax.set_xticks([]); ax.tick_params(length=0); [s.set_visible(False) for s in ax.spines.values()]
    axes[0].set_yticks(range(len(SCENES)), [s[0] for s in SCENES]); axes[1].set_yticks([])
    fig.legend(*axes[0].get_legend_handles_labels(), loc='lower left', ncol=len(names), frameon=False, bbox_to_anchor=(.12, -.03)); fig.savefig(out, bbox_inches='tight'); plt.close(fig)


ax_pad = lambda ax: 1 if ax.get_subplotspec().colspan.start == 0 else .5


if __name__ == '__main__':
    dict(tracks=tracks, bars=bars, pi=pi, compare=compare)[sys.argv[1]](*sys.argv[2:])
