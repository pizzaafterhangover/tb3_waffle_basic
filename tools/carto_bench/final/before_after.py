"""The same first lap mapped with the original and the final setting, plus the real robot's recording. Writes final/before_after.png. Run in carto_bench."""
import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from PIL import Image
F = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'; fm.fontManager.addfont(F); plt.rcParams['font.family'] = fm.FontProperties(fname=F).get_name()
FINAL = 'T3a05_S30_W10_R025'
PANELS = [('원래 설정', '시뮬레이션 첫 바퀴', 'E0_live_E0_s2_r1_nr_docker_r1'), ('최종 설정', '시뮬레이션 첫 바퀴', f'{FINAL}_live_E0_s2_r1_nr_docker_r5'),
          ('원래 설정', '실물 로봇 기록 (12월 11일)', 'E0_real_1211_1142_docker_r5'), ('최종 설정', '실물 로봇 기록 (12월 11일)', f'{FINAL}_real_1211_1142_docker_r5')]
fig, ax = plt.subplots(2, 2, figsize=(11, 10.6), dpi=110)
for a, (who, drive, run) in zip(ax.flat, PANELS):
    m = np.array(Image.open(f'results/{run}.pgm').convert('L')).astype(int); j, i = np.where(m != 205); a.imshow(m[j.min():j.max()+1, i.min():i.max()+1], cmap='gray', vmin=0, vmax=255, interpolation='nearest')
    a.set_title(f'{who}', loc='left', fontsize=15, fontweight='bold', color='#1f1f1f'); a.set_title(drive, loc='right', fontsize=11, color='#5f5f5f'); a.axis('off')
fig.tight_layout(h_pad=2, w_pad=2); fig.savefig('final/before_after.png')
