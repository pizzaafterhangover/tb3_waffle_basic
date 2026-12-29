#!/usr/bin/env python3
"""tables.md of the report: every parameter with every value tried, and every variant with its results.   tables.py FINAL"""
import collections, json, re, sys
from pathlib import Path
import yaml
import lab
FINAL = sys.argv[1]
V = json.loads(Path('variants.json').read_text()); BASE = yaml.safe_load(lab.BASE.read_text())
STAGE = {'old': '1차', 'wheel': '1차', 'thick': '2차', '': '최종 장면'}
PLACE = dict(loop='9곳 경로', wall='벽 옆', box='상자', home='출발점 복귀', six='6개 waypoint', nook='좁은 칸')


def flat(name):
    c = dict(V.get(name, {})); shim = c.pop('shim', None); c.pop('tree', None) if False else None
    return {**{k.replace('FollowPath.', 'MPPI.', 1): v for k, v in c.items()}, **({'shim': '있음', **{f'shim.{k}': v for k, v in shim.items()}} if shim else {})}


def original(key):
    if key == 'tree': return 'navigate.xml'
    if key.startswith('shim'): return '없음'
    top, *rest = key.split('.')
    at = BASE['controller_server']['ros__parameters']['FollowPath'] if top == 'MPPI' else BASE[top][top]['ros__parameters'] if top.endswith('_costmap') else BASE[top]['ros__parameters']
    for part in rest:
        if part not in at: return {'near_collision_cost': 253, 'xy_goal_tolerance_buffer': 0.0, 'footprint_padding': 0.01}.get(part, '(기본값)')
        at = at[part]
    return at


show = lambda v: str(v).replace('True', 'true').replace('False', 'false')
results, rec = collections.defaultdict(lambda: collections.defaultdict(lambda: [0, 0])), Path('out')
for folder, stage in STAGE.items():
    for f in sorted((rec / folder).glob('*.json')):
        m = re.fullmatch(r'(.+?)_(loop|wall|box|home|six|nook)(?:_[abrs])?_\d+(.*)', f.stem)
        if not m or m[3]: continue
        for k in json.loads(f.read_text())['records']:
            if re.search(r'\d$', k['goal']):
                n = results[m[1]][stage, PLACE[m[2]]]; n[1] += 1; n[0] += k['status'] == 'ok'
used = [n for n in V if results[n]]
out = ['### 파라미터마다 시도한 값 전부', '', '| 파라미터 | 원래 값 | 시험한 값 | 최종 값 |', '|---|---|---|---|']
keys = dict.fromkeys(k for n in used for k in flat(n))
for k in sorted(keys, key=lambda k: (k not in flat(FINAL), k)):
    tried = dict.fromkeys(show(flat(n)[k]) for n in used if k in flat(n)); o = show(original(k)); last = show(flat(FINAL).get(k, original(k)))
    out.append(f"| `{k}` | {o} | {', '.join(t for t in tried if t != o) or '-'} | {'**' + last + '**' if last != o else '그대로'} |")
out += ['', '### 시험한 조합 전부', '', '바뀐 점은 가장 비슷한 앞 조합과의 차이입니다. 1차와 2차는 장면을 고치기 전이라 최종 장면의 숫자와 바로 비교할 수 없습니다.', '', '| 이름 | 바뀐 점 | 도착 / 목표 |', '|---|---|---|']
seen = {'base': {}}
line = lambda n: '<br>'.join(f'{s} {p} {a}/{b}'.replace(' ', '\u00a0') for (s, p), (a, b) in results[n].items())
out.append(f"| base | 원래 값 | {line('base')} |")
for n in used:
    if n == 'base': continue
    c = flat(n); diff = lambda p: {k for k in c.keys() | p.keys() if c.get(k) != p.get(k)}
    near = min(seen, key=lambda s: (len(diff(seen[s])), s != 'base')); d = diff(seen[near])
    text = ', '.join(f"`{k}` {show(c.get(k, '원래 값'))}" for k in sorted(d) if not (k.startswith('shim.') and 'shim' in d)) or '같음'
    out.append(f"| {'**' + n + '**' if n == FINAL else n} | {near if near != 'base' else '원래 값'} + {text} | {line(n)} |"); seen[n] = c
Path('tables.md').write_text('\n'.join(out) + '\n'); print(len(used), 'variants,', len(keys), 'parameters')
