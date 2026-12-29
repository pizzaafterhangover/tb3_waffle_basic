"""est2.py DRIVE LEG: AMCL against the truth, from the recorded amcl_pose"""
import json,sys,math,re,numpy as np,lab
r=json.load(open(f'out/{sys.argv[1]}.json'));d=np.load(f'out/{sys.argv[1]}.npz');k=next(x for x in r['records'] if x['goal']==sys.argv[2]);G=lab.COURSES[r['course']][int(re.search(r'\d+$',sys.argv[2]).group())-1]
e=d['estimates'];e=e[(e[:,0]>=k['began'])&(e[:,0]<=k['ended'])]
for t,x,y,a,X,Y,A in e:
    dx,dy=x-X,y-Y;c,s=math.cos(A),math.sin(A);w=d['cmd_vel_nav'];w=w[(w[:,0]>=t)&(w[:,0]<t+.12)]
    print(f"{t-k['began']:5.1f}s yaw {math.degrees(A):6.1f} | believes dist {100*math.dist((x,y),G[:2]):4.1f} cm, error map ({100*dx:+.1f},{100*dy:+.1f}) body ({100*(c*dx+s*dy):+.1f},{100*(-s*dx+c*dy):+.1f}) yaw {math.degrees(math.remainder(a-A,math.tau)):+.1f} | w {w[:,2].mean() if len(w) else 0:+.2f}")
