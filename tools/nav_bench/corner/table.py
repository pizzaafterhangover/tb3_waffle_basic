# Summary of the lab runs in out/: python3 table.py TEST
import ast,glob,sys,collections
T=sys.argv[1]; R=collections.defaultdict(list)
for f in sorted(glob.glob(f'out/{T}_*.txt')):
    v=f[len(f'out/{T}_'):-4].rsplit('_',1)[0]
    R[v]+=[ast.literal_eval(l) for l in open(f) if l.startswith("{'bay")]
for v,q in R.items():
    n=len(q); print('%-8s corners %2d | turned round inside %2d | out again %2d | refused %4d, given up %3d | slowest in %.0f s, mean %.0f s | closest %.1f cm | failed at'%(v,n,sum(a['into'][0]=='succeeded' for a in q),sum(a['out'] and a['into'][0]=='succeeded' for a in q),sum(a['stops_in']['collision']+a['stops_out']['collision'] for a in q),sum(a['stops_in']['given_up']+a['stops_out']['given_up'] for a in q),max(a['into'][1] for a in q),sum(a['into'][1] for a in q)/n,100*min(a.get('closest',a.get('closest_in',9)) for a in q)),collections.Counter(a['bay'] for a in q if a['into'][0]!='succeeded' or not a['out']))
