"""CPU against accuracy (4-minute drive) and Pi CPU over a 31-minute live drive. Writes final/cpu_accuracy.png. Run in carto_bench."""
import csv
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
font_manager.fontManager.addfont('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
plt.rcParams.update({'font.family': font_manager.FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc').get_name(), 'font.size': 12, 'axes.unicode_minus': False})
INK, MUTED, GRID, BLUE, ORANGE = '#1f1f1f', '#5f5f5f', '#e8e8e8', '#257de0', '#f47230'
# Pi SLAM CPU: mean of the arena_tune runs in results.csv. Error: mean of five first-lap bags without fake points (results/rescore/final.py nr)
POINTS = [('원래 설정 (E0)', 149.2, 6.20, (-8, 10), 'right'), ('B1', 148.8, 2.61, (0, 12), 'center'), ('정확도형', 79.4, 1.62, (12, -4), 'left'), ('균형형', 64.1, 1.73, (0, 12), 'center'), ('절약형', 57.5, 1.86, (-12, -4), 'right')]
def per_minute(run, minutes=31):
    rows = [{k: float(v or 'nan') for k, v in r.items()} for r in csv.DictReader(open(f'results/{run}.timeline.csv'))]; t0 = rows[0]['t_s']; out = []
    for k in range(minutes):
        q = [r for r in rows if k*60 <= r['t_s']-t0 <= k*60+60]; out.append(25*(q[-1]['machine_busy_s']-q[0]['machine_busy_s'])/(q[-1]['t_s']-q[0]['t_s']))
    return out
old, prev, new = per_minute('G_S15_P100_N120_live_long_s9_r1'), per_minute('T3_S30_W10_live_long_s31_r1'), per_minute('T3a05_S30_W10_R025_live_long_s9_pi_r1', 15)
assert max(old) > 50 and max(prev) < 18 and max(new) < 70, 'numbers no longer match the report'
fig, (a, b) = plt.subplots(1, 2, figsize=(13, 5.4), dpi=130); fig.patch.set_facecolor('white')
for name, x, y, off, ha in POINTS:
    a.scatter(x, y, s=80, color=BLUE if name == '균형형' else '#8a8a8a', edgecolor='white', linewidth=2, zorder=3)
    a.annotate(name, (x, y), off, textcoords='offset points', ha=ha, color=INK)
a.set(xlim=(0, 175), ylim=(0, 7), xlabel='Pi에서 SLAM이 쓴 CPU 시간 (초, 4분 주행)', ylabel='첫 바퀴 위치 오차 (cm, 5회 평균)')
a.set_title('짧은 주행: 왼쪽 아래일수록 좋음', loc='left', color=INK, fontweight='bold')
m = range(1, 32)
b.plot(m, old, color=BLUE, lw=2); b.annotate('균형형 (탈락)', (21, old[20]), (0, 10), textcoords='offset points', ha='left', color=INK)
b.plot(m, prev, color='#8a8a8a', lw=2); b.annotate('이전 후보 (5cm 칸)', (22, prev[21]), (0, -16), textcoords='offset points', ha='left', color=INK)
b.plot(range(1, 16), new, color=ORANGE, lw=2); b.annotate('최종 설정 (15분만 잼)', (15, new[-1]), (8, 8), textcoords='offset points', ha='left', color=INK)
b.axhline(70, color=MUTED, lw=1, ls=(0, (4, 3))); b.text(1, 71, '합격선 70%', color=MUTED)
b.set(xlim=(0, 32), ylim=(0, 80), xlabel='주행 시작 후 시간 (분)', ylabel='Pi 전체 CPU (%, 1분 평균)')
b.set_title('긴 주행: 최종 설정은 늘지 않음', loc='left', color=INK, fontweight='bold')
for x in (a, b):
    x.grid(color=GRID, lw=.8); x.set_axisbelow(True); x.tick_params(colors=MUTED, length=0); x.xaxis.label.set_color(MUTED); x.yaxis.label.set_color(MUTED)
    for s in ('top', 'right', 'left'): x.spines[s].set_visible(False)
    x.spines['bottom'].set_color('#bdbdbd')
fig.text(.01, .005, '시뮬레이션 주행 기준, 각 1회. 최종 설정의 4분 주행 CPU는 Pi에서 재지 않아 왼쪽에 없음. 최종 설정은 녹화를 Pi에서 재생한 값이고, 나머지 둘은 실시간 시뮬레이션.', color=MUTED, fontsize=10)
fig.tight_layout(rect=(0, .035, 1, 1)); fig.savefig('final/cpu_accuracy.png')
