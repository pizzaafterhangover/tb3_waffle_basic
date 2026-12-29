"""The finished map of every setting on the same first lap, one picture per parameter group plus one overview. Writes final/maps/. Run in carto_bench: python3 final/maps.py"""
import json, os, re, sys
from concurrent.futures import ProcessPoolExecutor
sys.dont_write_bytecode = True; sys.path.insert(0, 'final')
sys.argv = sys.argv[:1]; exec(open('results/rescore/map_size.py').read().split("\nif __name__=='__main__':")[0])  # brings score() and many short global names
import report_table as TABLE
import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from PIL import Image
from matplotlib import font_manager as fm
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'; fm.fontManager.addfont(FONT); plt.rcParams['font.family'] = fm.FontProperties(fname=FONT).get_name(); plt.rcParams['font.sans-serif'] = plt.rcParams['font.family']
INK, SUB = '#1f1f1f', '#5f5f5f'
def find(c): return next(p for p in (f'results/{c}_live_E0_s2_r1_docker_r1', f'results/{c}_live_E0_s2_r1_imu_docker_r1', f'results/gallery/{c}') if os.path.exists(p + '.pgm'))
def load(c):
    global RES
    p = find(c); RES = json.load(open(p + '.json')).get('map_resolution', .05); m = np.array(Image.open(p + '.pgm').convert('L')).astype(int); s = score(np.pad(m, 20, constant_values=205))
    j, i = np.where(m != 205); return c, m[j.min():j.max()+1, i.min():i.max()+1], s
def verdict(w): return '최종' if '최종 설정' in w else '채택' if '채택' in w.replace('미채택', '') else '탈락' if '탈락' in w else '미채택' if '미채택' in w else '통과' if '통과' in w else '기준, 확인용'
def tile(a, c, label, w, M, size):
    m, (f, g, off) = M[c]; a.imshow(m, cmap='gray', vmin=0, vmax=255, interpolation='nearest'); a.set_anchor('N'); a.set_xticks([]); a.set_yticks([]); [s.set_visible(False) for s in a.spines.values()]
    a.set_title(label, loc='left', fontsize=size, fontweight='bold', color=INK); a.set_xlabel(f'{verdict(w)}\n없는 벽 {f}, 빠진 벽 {g}칸, 벽 오차 {off:.0f}mm' if size > 8 else verdict(w), loc='left', fontsize=size - 2, color=SUB)
if __name__ == '__main__':
    os.makedirs('final/maps', exist_ok=True); rows = [r for _, _, g in TABLE.GROUPS for r in g]
    with ProcessPoolExecutor(12) as x: M = {c: (m, s) for c, m, s in x.map(load, sorted({c for c, *_ in rows} | {b for _, b, _ in TABLE.GROUPS}))}
    text = {c: (v, w) for c, v, w in rows}; clean = lambda t: re.sub(r'[*`]', '', t)
    def wrap(t, n):
        out = ['']
        for word in clean(t).split(' '): out = out + [word] if out[-1] and len(out[-1]) + len(word) >= n else out[:-1] + [(out[-1] + ' ' + word).strip()]
        return '\n'.join(out)
    for k, (title, base, g) in enumerate(TABLE.GROUPS, 1):
        show = ([(base, '비교 기준: ' + {'E0': '원래 설정', 'B1': 'B1'}.get(base, base), '')] if base not in [c for c, *_ in g] else []) + [(c, wrap(v, 20), w) for c, v, w in g]
        n = min(4, len(show)); h = -(-len(show) // n); fig, ax = plt.subplots(h, n, figsize=(3.7 * n, H := 4.4 * h + .75), dpi=100, squeeze=False); [a.axis('off') for a in ax.flat[len(show):]]
        for a, (c, v, w) in zip(ax.flat, show): tile(a, c, v, w, M, 13)
        fig.suptitle(clean(title), x=.012, ha='left', y=1 - .12 / H, va='top', fontsize=17, fontweight='bold', color=INK); fig.subplots_adjust(left=.05 / n, right=1 - .03 / n, top=1 - 1.2 / H, bottom=.6 / H, hspace=.42, wspace=.05); fig.savefig(f'final/maps/{k:02d}.png'); plt.close(fig)
    n = 10; h = -(-len(rows) // n); fig, ax = plt.subplots(h, n, figsize=(20, 2.12 * h), dpi=100); [a.axis('off') for a in ax.flat[len(rows):]]
    for a, (c, v, w) in zip(ax.flat, rows): tile(a, c, c, w, M, 8)
    fig.tight_layout(h_pad=.8, w_pad=.6); fig.savefig('final/maps/all.png')
    WHY = [('원래 설정, 첫 바퀴', 'E0_live_E0_s2_r1_docker_r1', '벽이 두 겹'), ('실시간 스캔 매칭 끔, 3바퀴', 'E2a_arena_tune_docker_r1', '지도가 무너짐'), ('균형형, Pi에서 31분', 'G_S15_P100_N120_live_long_s9_r1', '계산이 밀려 없는 벽 44칸'),
           ('지우는 기준 0.5㎡, 실물 기록', 'T3_S30_W10_R025_real_1211_1142_docker_r5', '왼쪽 위 구석이 사라짐'), ('최종 설정, 실물 기록', 'T3a05_S30_W10_R025_real_1211_1142_docker_r5', '구석이 남음'), ('최종 설정, PC에서 31분', 'T3a05_S30_W10_R025_live_long_s9_docker_r5', '없는 벽 0, 빠진 벽 0칸')]
    fig, ax = plt.subplots(2, 3, figsize=(12.6, 8.9), dpi=100)
    for a, (t, p, why) in zip(ax.flat, WHY):
        m = np.array(Image.open(f'results/{p}.pgm').convert('L')).astype(int); j, i = np.where(m != 205); a.imshow(m[j.min():j.max()+1, i.min():i.max()+1], cmap='gray', vmin=0, vmax=255, interpolation='nearest'); a.set_anchor('N'); a.set_xticks([]); a.set_yticks([]); [q.set_visible(False) for q in a.spines.values()]
        a.set_title(t, loc='left', fontsize=13, fontweight='bold', color=INK); a.set_xlabel(why, loc='left', fontsize=12, color=SUB)
    fig.tight_layout(h_pad=1.5, w_pad=1.5); fig.savefig('final/maps/why.png')
    print(len(rows), 'maps,', len(TABLE.GROUPS), 'groups'); json.dump({c: [int(s[0]), int(s[1]), round(float(s[2]), 1)] for c, (m, s) in M.items()}, open('final/maps/scores.json', 'w'))
