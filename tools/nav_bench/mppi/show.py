"""show.py [--pi] [--legs] PATTERN...   one line per drive from out/*.json; --legs: every leg"""
import json, sys, glob, re, numpy as np
from pathlib import Path
legs = '--legs' in sys.argv; pats = [a for a in sys.argv[1:] if not a.startswith('--')] or ['*']
def cpu(stem, recs):
    rows = []
    for l in open(stem + '.cpu'):
        t, *kv = l.split(); t = float(t)
        if any(r['began'] + 1 < t <= r['ended'] for r in recs): rows.append({k: float(v) for k, v in (x.split('=') for x in kv)})
    if not rows: return ''
    c = [r['all'] for r in rows]; names = sorted({k for r in rows for k in r} - {'all', 'temp', 'mhz'}, key=lambda k: -np.mean([r.get(k, 0) for r in rows]))
    return f"  Pi {np.mean(c):.0f}% p95 {np.percentile(c, 95):.0f} max {max(c):.0f} {max(r['temp'] for r in rows):.0f}C {min(r['mhz'] for r in rows):.0f}MHz | " + ' '.join(f"{k.replace('_server','')}={np.mean([r.get(k, 0) for r in rows]):.0f}" for k in names[:7])
for f in sorted({f for p in pats for f in glob.glob(f'out/{p}.json')}):
    r = json.load(open(f)); f3 = lambda k, n=2: '-' if r.get(k) is None else f'{r[k]:.{n}f}'
    ob = {x['goal']: x for x in r['records'] if x['goal'] in ('box', 'person')}
    print(f"{Path(f).stem:26s} {r['reached']}/{r['goals']} {f3('seconds',0):>4s}s off {f3('off_p95')}/{f3('off_max')} wall {f3('wall_min',3)} zig {f3('zigzag',1)} last15 {f3('last_15cm_s',1)} mon {f3('monitor_s',1)} miss {r['control_misses']} gap95 {f3('command_gap_p95',3)} old {r.get('old_scans')} rtf {f3('real_time_factor',3)} "
          + ' '.join(f"{k}:{x['status']} {x['seconds']:.0f}s gap {-1 if x['gap_min'] is None else x['gap_min']:.2f}/{-1 if x['gap_min_driving'] is None else x['gap_min_driving']:.2f}" for k, x in ob.items()) + ('' if r['status'] == 'ok' else '  ' + r['status']))
    if r['pi']: print(cpu(f[:-5], r['records']))
    if legs:
        for x in r['records']: print(f"     {x['goal']:7s}{x['status']:8s}{x['seconds']:5.1f}s err {100*x['error_m']:5.1f}cm {x['error_deg']:5.1f}deg off {x['off_p95']:.2f}/{x['off_max']:.2f} wall {x['wall_min']:.3f} way {x['driven']:.2f}/{x['plan_length'] or 0:.2f} last15 {x['last_15cm_s'] or 0:.1f} zig {x['zigzag']:.1f} halts {x['halts']}")
