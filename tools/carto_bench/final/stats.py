"""Statistics, distribution plot and ranking of the main settings over the same 13 simulated drives. Prints Markdown, writes final/distribution.png. Run in carto_bench with ROS sourced: python3 final/stats.py FINAL_CONFIG"""
import concurrent.futures as cf, glob, re, subprocess, sys
import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
F = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'; fm.fontManager.addfont(F); plt.rcParams['font.family'] = fm.FontProperties(fname=F).get_name()
SETS = [('원래 설정', 'E0'), ('균형형', 'G_S15_P100_N120'), ('이전 후보 (5cm 칸)', 'T3_S30_W10'), ('최종 설정', sys.argv[1])]
BAGS = [f'arena_{x}_nr' for x in ('slow_pause5', 'turn_slow', 'tune', 'check', 'slow')] + [f'nav_{x}' for x in ('N1_P_forward_s22', 'N1_P_forward_s23', 'N1_P_forward_s27', 'F1_070_P_forward_s27')] + [f'arena_lap_s{i}' for i in (14, 15, 16, 17)]
def newest(c, b): return sorted(glob.glob(f'results/{c}_{b}_docker_r[45].tf.npz'))[-1][8:-7]
def drive(b):
    t = subprocess.run([sys.executable, '-W', 'ignore', 'results/rescore/start_tf.py', b] + [newest(c, b) for _, c in SETS], capture_output=True, text=True, check=True, env={**__import__('os').environ, 'OMP_NUM_THREADS': '1'}).stdout
    v = re.findall(r' mean\s+([\d.]+) max\s+([\d.]+) cm', t); assert len(v) == len(SETS), t; return np.array(v, float)
def walls(c):
    t = subprocess.run([sys.executable, '-W', 'ignore', 'results/rescore/map_table.py', c, ','.join(BAGS)], capture_output=True, text=True, check=True).stdout
    want = {}
    for b in BAGS:
        rep = newest(c, b)[-1]; want[b] = next(tuple(map(float, re.search(r'false\s+(\d+) missing\s+(\d+) off\s+([\d.]+)', l).groups())) for l in t.splitlines() if f'{b}' in l and f'r{rep} false' in l)
    return np.mean(list(want.values()), axis=0)
with cf.ThreadPoolExecutor(5) as p: D = np.array(list(p.map(drive, BAGS))); W = np.array(list(p.map(walls, [c for _, c in SETS])))
mean, worst = D[:, :, 0], D[:, :, 1]
print(f'**주행 중 위치 오차 (cm, 같은 주행 {len(BAGS)}개, 주행마다 평균 오차 한 값)**\n\n| 설정 | 최소 | 중앙값 | 평균 | 표준편차 | 최대 | 한순간 가장 큰 오차 |\n|---|---|---|---|---|---|---|')
for i, (n, _) in enumerate(SETS): v = mean[:, i]; print(f'| {n} | {v.min():.1f} | {np.median(v):.1f} | **{v.mean():.1f}** | {v.std(ddof=1):.1f} | {v.max():.1f} | {worst[:, i].max():.1f} |')
rank = lambda v: [1 + int((np.round(v, 2) < x).sum()) for x in np.round(v, 2)]
R = list(zip(rank(mean.mean(0)), rank(worst.max(0)), rank(W[:, 2]), rank(W[:, 0] + W[:, 1])))
print('\n**종합 순위 (1이 가장 좋음, 괄호는 값)**\n\n| 설정 | 평균 오차 | 가장 큰 오차 | 벽 위치 오차 | 없는 벽 + 빠진 벽 |\n|---|---|---|---|---|')
for i, (n, _) in enumerate(SETS): print(f'| {n} | {R[i][0]} ({mean[:, i].mean():.1f}cm) | {R[i][1]} ({worst[:, i].max():.1f}cm) | {R[i][2]} ({W[i, 2]:.1f}mm) | {R[i][3]} (평균 {W[i, 0]:.1f} + {W[i, 1]:.1f}칸) |')
print('\n**주행별 평균 오차 / 가장 큰 오차 (cm)**\n\n| 주행 | ' + ' | '.join(n for n, _ in SETS) + ' |\n|---|' + '---|' * len(SETS))
for b, m, w in zip(BAGS, mean, worst): print(f'| `{b}` | ' + ' | '.join(f'{x:.1f} / {y:.1f}' for x, y in zip(m, w)) + ' |')
fig, a = plt.subplots(figsize=(10, 5.2), dpi=120)
for i, (n, _) in enumerate(SETS):
    a.scatter(i + np.linspace(-.16, .16, len(BAGS)), mean[:, i], s=52, color='#257de0' if n == '최종 설정' else '#8a8a8a', edgecolor='white', lw=1.5, zorder=3); a.plot([i - .26, i + .26], [mean[:, i].mean()] * 2, color='#1f1f1f', lw=2, zorder=4); a.text(i + .3, mean[:, i].mean(), f'{mean[:, i].mean():.1f}', va='center', color='#1f1f1f', fontsize=12)
a.set_xticks(range(len(SETS)), [n for n, _ in SETS], fontsize=12); a.set_xlim(-.5, len(SETS) - .4); a.set_ylim(0); a.set_ylabel('주행 중 평균 위치 오차 (cm)', color='#5f5f5f'); a.grid(axis='y', color='#e8e8e8'); a.set_axisbelow(True); a.tick_params(length=0, colors='#1f1f1f'); [s.set_visible(False) for s in a.spines.values()]
a.set_title('주행 13개의 위치 오차', loc='left', fontsize=14, fontweight='bold', color='#1f1f1f'); fig.text(.012, .012, '점 하나가 주행 하나, 검은 선은 평균. 시뮬레이션 녹화를 PC에서 재생한 값.', color='#5f5f5f', fontsize=10); fig.tight_layout(rect=(0, .035, 1, 1)); fig.savefig('final/distribution.png')
