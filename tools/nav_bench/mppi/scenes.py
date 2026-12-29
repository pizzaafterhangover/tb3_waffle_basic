#!/usr/bin/env python3
"""Success, time and wall distance per scene, with leg 4 of the six waypoints on its own.   scenes.py VARIANT..."""
import json, re, sys
from pathlib import Path
import numpy as np
for v in sys.argv[1:]:
    rows = {}
    for f in sorted(Path('out').glob(f'{v}_*.json')):
        m = re.fullmatch(rf'{v}_(.+?)_(\d+)((?:_(?!pi)[a-z]+)*)(_pi)?', f.stem)
        d = json.loads(f.read_text()); r = [k for k in d['records'] if re.search(r'\d$', k['goal'])]
        if 'follow' in d:
            print(f"  {f.stem}: 놓친 waypoint {d['follow']['missed']} 전체 {d['records'][0]['seconds']:.0f}s 벽 최소 {100 * d['records'][0]['wall_min']:.1f}cm", {k: v for k, v in d['follow'].items() if k not in ('missed', 'wall_min')}); continue
        scene = m[1] + m[3] + (m[4] or '')
        rows.setdefault(scene, []).append(r)
        if m[1].startswith('six'):
            rows.setdefault(scene + ' 4번째', []).append([k for k in r if k['goal'].endswith('4')])
    print(v)
    for scene, drives in sorted(rows.items()):
        k = [x for d in drives for x in d]; ok = [x for x in k if x['status'] == 'ok']
        if k:
            print(f"  {scene:24s} {len(drives)}회 {len(ok):3d}/{len(k):3d} 목표당 {np.mean([x['seconds'] for x in ok]) if ok else float('nan'):5.1f}s 최대 {max(x['seconds'] for x in k):5.1f}s 벽 최소 {100 * min(x['wall_min'] for x in k):4.1f}cm 도착 오차 {100 * np.mean([x['error_m'] for x in ok]) if ok else float('nan'):4.1f}cm {np.mean([x['error_deg'] for x in ok]) if ok else float('nan'):4.1f}도")
