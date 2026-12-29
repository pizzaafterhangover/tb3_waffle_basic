"""judge.py OUT: hangs per condition, and the chance (Fisher, one-sided) that the difference from the first condition is luck."""
import collections, json, sys
from scipy.stats import beta, fisher_exact
rows = [json.loads(line) for line in open(sys.argv[1])]
part = collections.defaultdict(list)
for r in rows: part[r['range'], r['id'], str(r['delay'])].append(r)
base = part['LOCALHOST', 'A0', '0']; hung = lambda p: sum(not r['result'].startswith('ok') for r in p)
for key, p in part.items():
    n, h = len(p), hung(p)
    chance = fisher_exact([[h, n - h], [hung(base), len(base) - hung(base)]], alternative='less')[1]
    print(f"{' '.join(key):16s} {h:2d}/{n}  95 % limit {100 * beta.ppf(.95, h + 1, n - h):4.1f} %  p {chance:.3f}  start {sorted(r['seconds'] for r in p)[n // 2]:4.1f} s  drops {sorted(r['udp_drops'] for r in p)[n // 2]:5d}  {dict(collections.Counter(r['result'] for r in p))}")
