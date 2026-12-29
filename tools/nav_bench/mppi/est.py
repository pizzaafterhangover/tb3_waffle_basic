"""est.py DRIVE LEG: where Nav2 thinks the robot is (start of each 10th plan) beside the truth"""
import json,sys,math,re,numpy as np,lab
r=json.load(open(f'out/{sys.argv[1]}.json'));d=np.load(f'out/{sys.argv[1]}.npz');k=next(x for x in r['records'] if x['goal']==sys.argv[2]);G=lab.COURSES[r['course']][int(re.search(r'\d+$',sys.argv[2]).group())-1];t=d['track']
for i,T in enumerate(d['plan_times']):
    if not k['began']<=T<=k['ended']: continue
    q=d[f'plan_{i}'];q=q.reshape(-1,q.shape[-1]);p=t[np.searchsorted(t[:,0],T).clip(0,len(t)-1)];c=d['cmd_vel_nav'];c=c[(c[:,0]>=T)&(c[:,0]<T+.2)]
    print(f"{T-k['began']:5.1f}s truth ({p[1]:.3f},{p[2]:.3f}) yaw {math.degrees(p[3]):6.1f} | thinks ({q[0,0]:.3f},{q[0,1]:.3f}) dist {100*math.dist(q[0,:2],G[:2]):4.1f} plan end ({q[-1,0]:.3f},{q[-1,1]:.3f}) n {len(q)} | cmd v {c[:,1].mean() if len(c) else 0:.2f} w {c[:,2].mean() if len(c) else 0:+.2f}")
