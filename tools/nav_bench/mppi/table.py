#!/usr/bin/env python3
"""One line per variant and course over all seeds.   table.py [PATTERN of out/*.json ...]"""
import collections, json, sys
from pathlib import Path
out, groups = Path(__file__).resolve().parent / 'out', collections.defaultdict(list)
for f in sorted({f for p in sys.argv[1:] or ['*'] for f in out.glob(p + '.json')}):
    d = json.loads(f.read_text())
    if d.get('status') == 'ok' and d.get('records'):
        parts = f.stem.split('_')
        at = next(i for i, p in enumerate(parts) if i and p.isdigit())
        if 'follow' in d:  # one record for the whole route: count the waypoints that were not missed
            f_ = d['follow']
            d['reached'] = d['goals'] - len(f_['missed'] or []) if f_['status'] == 4 else max((i for i, _ in f_['started']), default=0)
        groups['_'.join(parts[:at]) + ''.join('_' + p for p in parts[at + 1:])].append(d)
rows = []
for name, ds in groups.items():
    legs = [r for d in ds for r in d['records'] if r['goal'] not in ('box', 'person')]
    extra = {k: [r for d in ds for r in d['records'] if r['goal'] == k] for k in ('box', 'person')}
    ok = [r for r in legs if r['status'] == 'ok']
    goals, got = sum(d['goals'] for d in ds), sum(d['reached'] for d in ds)
    rows.append((got / goals, f"{name:18s} {len(ds)}회 도착 {got:3d}/{goals:3d} ({100 * got / goals:3.0f}%) 전부 {sum(d['reached'] == d['goals'] for d in ds)}/{len(ds)}  "
                 f"목표당 {sum(r['seconds'] for r in legs) / max(got, 1):5.1f}s 마지막15cm {sum(r['last_15cm_s'] or 0 for r in legs) / len(legs):4.1f}s 벽 {100 * min(r['wall_min'] for r in legs):4.1f}cm 경로이탈 {100 * sum(r['off_p95'] for r in legs) / len(legs):4.1f}cm "
                 f"좌우 {sum(r['zigzag'] for r in legs) / len(legs):3.1f} 놓침 {sum(d['control_misses'] for d in ds)} 상자 {sum(r['status'] == 'ok' for r in extra['box'])}/{len(extra['box'])} 사람 {sum(r['status'] == 'ok' for r in extra['person'])}/{len(extra['person'])} 닿음 {sum((r.get('gap_min_driving') or 1) < 0 for r in extra['person'])}"))
print(*[t for _, t in sorted(rows, reverse=True)], sep='\n')
