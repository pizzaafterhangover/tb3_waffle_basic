"""stuck.py DRIVE LEG: pose relative to the goal, commands and heading every 1.5 s"""
import json,sys,math,numpy as np,lab
r=json.load(open(f'out/{sys.argv[1]}.json'));d=np.load(f'out/{sys.argv[1]}.npz');k=next(x for x in r['records'] if x['goal']==sys.argv[2]);G=lab.COURSES[r['course']][int(__import__('re').search(r'\d+$',sys.argv[2]).group())-1]
t=d['track'];
for s in np.arange(0,k['ended']-k['began'],float(sys.argv[3]) if len(sys.argv)>3 else 1.5):
    T=k['began']+s;p=t[np.searchsorted(t[:,0],T).clip(0,len(t)-1)];c=d['cmd_vel_nav'];c=c[(c[:,0]>=T)&(c[:,0]<T+.3)];w=d['commands'];w=w[(w[:,0]>=T)&(w[:,0]<T+.3)]
    b=math.degrees(math.remainder(math.atan2(G[1]-p[2],G[0]-p[1])-p[3],math.tau))
    print(f"{s:5.1f}s ({p[1]:.2f},{p[2]:.2f}) yaw {math.degrees(p[3]):6.1f} dist {100*math.dist(p[1:3],G[:2]):5.1f} goal at {b:6.1f}deg  mppi v {c[:,1].mean() if len(c) else 0:.3f} w {c[:,2].mean() if len(c) else 0:+.3f}  wheels v {w[:,1].mean() if len(w) else 0:.3f} w {w[:,2].mean() if len(w) else 0:+.3f}")
