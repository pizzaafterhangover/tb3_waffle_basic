"""judge.py FILE.jsonl [BASE...]: every setting against the base ones, paired by recorded drive. Leg 1 (the start) is left out."""
import json, sys
import numpy as np
R = [json.loads(l) for l in open(sys.argv[1])]; bases = sys.argv[2:] or ['base', 'base2']
runs = sorted({r['run'] for r in R}); at = {(r['setting'], r['run']): r for r in R}
legs = lambda s, q: np.abs(at[s, q]['leg_heading_deg'][1:])
base = np.array([np.mean([legs(b, q).mean() for b in bases]) for q in runs]); place = np.array([np.mean([at[b, q]['place_mean'] for b in bases]) for q in runs])
print(f'{len(runs)} drives; heading error at the start of a leg, deg; position error of the whole drive, cm\nsetting   mean   95 %   max  >4deg | change +- standard error  | position change | updates')
rows = []
for s in dict.fromkeys(r['setting'] for r in R):
    a = np.concatenate([legs(s, q) for q in runs]); d = np.array([legs(s, q).mean() for q in runs]) - base; p = np.array([at[s, q]['place_mean'] for q in runs]) - place
    se = d.std(ddof=1) / len(d) ** .5
    rows.append((a.mean(), f"{s:9s} {a.mean():4.2f}  {np.percentile(a, 95):5.1f} {a.max():5.1f}  {100 * (a > 4).mean():3.0f} % | {d.mean():+5.2f} +- {se:4.2f} {'better' if d.mean() < -2 * se and p.mean() < .3 else 'worse ' if d.mean() > 2 * se else '      '} | {p.mean():+5.2f} | {np.mean([at[s, q]['updates'] for q in runs]):.0f}  spread {np.median(np.concatenate([at[s, q]['leg_spread_deg'][1:] for q in runs])):.1f}"))
print('\n'.join(r[1] for r in sorted(rows)))
