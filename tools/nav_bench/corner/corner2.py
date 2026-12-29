# In and out of the narrow bays of arena_real_1: can the robot turn round and leave? Same NavFn + RPP copy as rpp.py, no robot, no Gazebo.
import sys, numpy as np, time
src=open(sys.argv[0].replace('corner2','rpp')).read(); exec(src[:src.index("def run(a)")])
O=m>60; D0=edt(~O)*R; free=(m>=0)&(m<25)
BAYS={'왼쪽 위':(-.425,.25,3.329,-1),'왼쪽 아래':(-.45,.25,1.454,-1),'가운데 위':(1.075,1.75,1.504,1),'가운데 아래':(1.80,2.475,1.429,-1),'오른쪽 위':(3.275,3.975,1.466,1),'오른쪽 아래':(3.25,3.93,-.396,1)}
cell=lambda x,y:(int((y-oy)/R),int((x-ox)/R)); dist=lambda x,y:D0[cell(x,y)]
def field2(o,goal,ins,rad):
    D=edt(~o)*R; c=np.where(D<ins,-1,50+.8*252*np.exp(-3*np.maximum(D-ins,0))*(D<rad)); c[(m<0)&(D>.05)]=-1; P=costs(c,cell(goal[0],goal[1])); return np.where(np.isfinite(P),P,np.nan)
from scipy.ndimage import binary_dilation
def leave(a):
    global F
    pad,rad,tcol,look,vmax,lp,tol,bay,dep,seed=a; E2=np.array([[.125+lp,.16+lp],[.125+lp,-.16-lp],[-.205-lp,-.16-lp],[-.205-lp,.16+lp],[.125+lp,.16+lp]]); F=np.vstack([np.linspace(E2[i],E2[i+1],18) for i in range(4)])
    x0,x1,yb,s=BAYS[bay]; rng=np.random.default_rng(seed); goal=((x0+x1)/2,yb+s*1.15)
    e=rng.normal(0,.02,2); NZ=binary_dilation(O)&~O; OL=O|(NZ&(rng.random(O.shape)<.5)); r=tol*np.sqrt(rng.random()); q=rng.random()*2*np.pi; x=(x0+x1)/2+r*np.cos(q)-e[0]; y=yb+s*dep+r*np.sin(q)-e[1]; t=(-s)*np.pi/2+rng.normal(0,np.radians(8)); start=dist(x,y)
    k_=np.round(e/R).astype(int); o2=O|np.roll(O,(k_[1],k_[0]),(0,1)); P=field2(o2,goal,.125+pad,rad); bad=0; pl=None; w0=0; Qv=[(0,0)]*2; close=9
    for k in range(20*60):
        if k%40==0:
            i,j=cell(x+e[0],y+e[1]); 
            if np.isnan(P[i-1:i+2,j-1:j+2]).all(): return 'nopath',start,close
            pl=path(P,x+e[0],y+e[1],goal)-e
        if s*(y-yb)>.75: return 'ok',start,close
        n=np.hypot(*(pl-[x,y]).T); i0=n.argmin(); q=np.where(n[i0:]>=look)[0]; c=pl[i0+q[0]] if len(q) else pl[-1]
        ex,ey=(c[0]-x)*np.cos(t)+(c[1]-y)*np.sin(t),-(c[0]-x)*np.sin(t)+(c[1]-y)*np.cos(t); L=np.hypot(ex,ey); ang=np.arctan2(ey,ex)
        if abs(ang)>.38: v,w=0,np.clip(.5*np.sign(ang),w0-.1,w0+.1)
        else:
            kap=2*ey/max(L*L,1e-6); v=vmax; rr=abs(1/kap) if kap else 99
            if rr<.9: v=max(.05,v*rr/.9)
            w=v*kap
        dt=R/v if v>0 else 2*np.arcsin(R/2/.274)/max(abs(w),.05); px,py,pt=x,y,t; T=0; col=False
        while T<tcol:
            T+=dt; px+=dt*v*np.cos(pt); py+=dt*v*np.sin(pt); pt+=dt*w
            if np.hypot(px-x,py-y)>L: break
            if hit(OL,px,py,pt): col=True; break
        bad=bad+1 if col else 0; w0=0 if col else w; Qv.append((0,0) if col else (v,w)); v,w=Qv.pop(0); x+=v*.05*np.cos(t); y+=v*.05*np.sin(t); t+=w*.05
        c_,s_=np.cos(t),np.sin(t); f=F[::3]*[.125/(.125+lp),.16/(.16+lp)]; close=min(close,min(dist(x+u*c_-g*s_,y+u*s_+g*c_) for u,g in f))
        if bad>160: return 'turn',start,close
    return 'time',start,close
if __name__=='__main__':
    print('map specks near a bay centre:'); 
    for b,(x0,x1,yb,s) in BAYS.items():
        xs=(x0+x1)/2; ds=np.arange(.2,.45,.05); print(' %-12s width %.2f'%(b,x1-x0),' nearest wall at depth:',' '.join('%.0f:%.0f'%(100*q,100*dist(xs,yb+s*q)) for q in ds),'cm')
    BAYS.pop('왼쪽 위'); B=list(BAYS)
    V={'now':(.1,.7,1.5,.26,.26,.01,.045),'inflation .3':(.1,.3,1.5,.26,.26,.01,.045),'wall margin 5':(.05,.7,1.5,.26,.26,.01,.045),'goal tol 2.5':(.1,.7,1.5,.26,.26,.01,.025),'local pad 0':(.1,.7,1.5,.26,.26,0,.045),'tol 2.5+pad 0':(.1,.7,1.5,.26,.26,0,.025)}
    deps=(.25,.30,.35,.40,.45,.50); n=12; jobs=[(*v,b,d_,i) for v in V.values() for d_ in deps for b in B for i in range(n)]; t0=time.time()
    with Pool(18) as p: out=p.map(leave,jobs,chunksize=4)
    N=len(B)*n; i=0
    for v in V:
        r=[]
        for d_ in deps: o=out[i:i+N]; i+=N; r.append('%2d/%d (no path %d) %s'%(sum(q[0]=='ok' for q in o),N,sum(q[0]=='nopath' for q in o),'/'.join('%d'%sum(q[0]=='ok' for q in o[k*n:k*n+n]) for k in range(len(B)))))
        print('%-14s'%v,' | '.join('%.0f: %s'%(100*d_,q) for d_,q in zip(deps,r)))
    print('%.0f s'%(time.time()-t0))
