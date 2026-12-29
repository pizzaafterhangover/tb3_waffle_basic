#!/usr/bin/env python3
"""Fills the @numbers@ of REPORT.template.md into REPORT.md from out/, draws its pictures and prints the PDF.   report.py [--draft]"""
import glob, importlib.util, json, re, subprocess, sys
from pathlib import Path
import numpy as np

HERE = Path(__file__).parent


def legs(variant, course, end='', want=''):
    return [k for f in glob.glob(f'out/{variant}_{course}_[0-9]{end}.json') for k in json.load(open(f))['records'] if re.search(r'\d$', k['goal']) and k['goal'].endswith(want)]


values = {}
def put(name, rows):
    ok = [k['seconds'] for k in rows if k['status'] == 'ok']
    values[name] = f'{len(ok)}/{len(rows)}'
    values[name + '_t'] = f'{np.mean(ok):.0f}초' if ok else '도착 없음'
    values[name + '_e'] = f"{100 * np.mean([k['error_m'] for k in rows if k['status'] == 'ok']):.0f} cm" if ok else '-'
    values[name + '_w'] = f"{100 * min(k['wall_min'] for k in rows):.1f} cm" if rows else '-'


for tag, v in (('', 'W3'), ('T', 'Y2'), ('base_', 'base')):
    for name, course in (('nook', 'nook_[rs]'), ('six', 'six_[rs]'), ('home', 'home'), ('loop', 'loop')):
        put(tag + name if tag == 'base_' else name + tag, legs(v, course))
    if tag != 'base_':
        put('leg4' + tag, legs(v, 'six_[rs]', want='4'))
        f = [json.load(open(p))['follow'] for p in glob.glob(f'out/{v}_six_[rs]_[0-9]_follow.json')]
        values['follow' + tag] = f"{sum(not x['missed'] for x in f)}/{len(f)}"
put('arm', legs('W3', 'six_r', '_arm')); put('noarm', legs('W3', 'six_r', '_arm_norear'))
for tag, v in (('', 'W3'), ('T', 'Y2')): put('all' + tag, [k for c in ('nook_[rs]', 'six_[rs]', 'home', 'loop') for k in legs(v, c)])
values['legs'] = str(len([k for c in ('nook_[rs]', 'six_[rs]', 'home', 'loop') for k in legs('W3', c)]))
if '--draft' in sys.argv:
    print(values); sys.exit()
text = (HERE / 'REPORT.template.md').read_text()
missing = [m for m in re.findall(r'@(\w+)@', text) if m not in values]; assert not missing, missing
text = re.sub(r'@(\w+)@', lambda m: values[m[1]], text)
fig = lambda *a: subprocess.run([sys.executable, 'figs.py', *a], check=True)
three = ('원래 값=base', '최종 값=W3', '최종 값 + 트리 수정=Y2')
fig('compare', 'report/compare.png', *three)
for course in ('nook_s', 'six_r', 'loop'): fig('tracks', f'report/{course}.png', course, *three)
fig('pi', 'report/pi.png', '원래 값=base_loop_1_pi', '최종 값=W3_loop_1_pi')
text += '\n\n## 부록 A. 시험한 값 전부\n\n' + (HERE / 'tables.md').read_text()
for title, file in (('부록 B. 바꾼 파일의 diff (nav2.yaml, nav2.launch.py, package.xml)', 'final.diff'), ('부록 C. 선택 사항 diff (navigate.xml)', 'navigate.diff')):
    text += f'\n\n## {title}\n\n```diff\n{(HERE / file).read_text().strip()}\n```\n'
(HERE / 'REPORT.md').write_text(text)
source = (HERE.parent / 'final/share.py').read_text().split("\ntext = (OUT / 'REPORT.md')")[0]
space = {'__file__': str(HERE.parent / 'final/share.py'), '__name__': 'share'}; exec(source, space)
space['share'](text, HERE, HERE / 'MPPI_보고서.pdf', 'MPPI 파라미터 최적화 보고서')
