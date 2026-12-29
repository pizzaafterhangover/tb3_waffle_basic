# Offline copy of NavFn + RPP + its collision check on the real map with the box. Path every 2 s, as in tree.xml.
import sys, itertools, numpy as np
from multiprocessing import Pool
from scipy.ndimage import distance_transform_edt as edt, map_coordinates as mc
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
from functools import lru_cache
d=np.load(sys.argv[1]); m=d['map']; R,ox,oy=d['map_i']; H,W=m.shape
def world(box):
    o=(m>60)
    if box: x0,x1,y0,y1=box; o=o.copy(); o[int((y0-oy)/R):int((y1-oy)/R)+1,int((x0-ox)/R):int((x1-ox)/R)+1]=1
    return o
def costs(c,g):
    ids=np.arange(H*W).reshape(H,W); I=[];J=[];V=[]
    for a,b in ((0,1),(1,0),(1,1),(1,-1),(1,2),(2,1),(1,-2),(2,-1)):
        A=(slice(0,H-a),slice(max(0,-b),W-max(0,b))); B=(slice(a,H),slice(max(0,b),W+min(0,b))); k=(c[A]>0)&(c[B]>0); I.append(ids[A][k]); J.append(ids[B][k]); V.append(np.hypot(a,b)*(c[A][k]+c[B][k])/2)
    G=coo_matrix((np.concatenate(V),(np.concatenate(I),np.concatenate(J))),shape=(H*W,H*W)).tocsr(); return dijkstra(G,directed=False,indices=g[0]*W+g[1]).reshape(H,W)
def field(o,goal,ins):
    D=edt(~o)*R; c=np.where(D<ins,np.inf,50+.8*252*np.exp(-3*np.maximum(D-ins,0))*(D<.7)); c[(m<0)&(D>.05)]=np.inf
    c=np.where(np.isfinite(c),c,-1); g=(int((goal[1]-oy)/R),int((goal[0]-ox)/R)); P=costs(c,g); return np.where(np.isfinite(P),P,np.nan)
def path(P,x,y,goal):
    big=np.nanmax(P)*1.5; Q=np.where(np.isnan(P),big,P); gy,gx=np.gradient(Q); p=[(x,y)]
    for _ in range(1500):
        i,j=(p[-1][1]-oy)/R-.5,(p[-1][0]-ox)/R-.5; a,b=mc(gx,[[i],[j]],order=1)[0],mc(gy,[[i],[j]],order=1)[0]; n=np.hypot(a,b)
        if n==0 or np.hypot(p[-1][0]-goal[0],p[-1][1]-goal[1])<.04: break
        p.append((p[-1][0]-.5*R*a/n,p[-1][1]-.5*R*b/n))
    return np.array(p+[goal])
E_=np.array([[.135,.17],[.135,-.17],[-.215,-.17],[-.215,.17],[.135,.17]]); F=np.vstack([np.linspace(E_[i],E_[i+1],18) for i in range(4)])
def hit(o,x,y,t):
    c,s=np.cos(t),np.sin(t); i=((y+F[:,0]*s+F[:,1]*c-oy)/R).astype(int); j=((x+F[:,0]*c-F[:,1]*s-ox)/R).astype(int); return o[i.clip(0,H-1),j.clip(0,W-1)].any()
def run(a):
    vmax,look,tcol,ins,box,start,goal,seed,ex_,ey_,lag=a; rng=np.random.default_rng(seed); o=world(box); P=field(o,goal,ins); x,y,t=start; x+=rng.normal(0,.015); y+=rng.normal(0,.015); bad=0; pl=None; tr=[]; w0=0; turning=False; Qv=[(0,0)]*lag; close=9; D=edt(~o)*R
    for k in range(20*120):
        if k%40==0: pl=path(P,x+ex_+rng.normal(0,.005),y+ey_+rng.normal(0,.005),goal)-[ex_,ey_]
        if np.hypot(x+ex_-goal[0],y+ey_-goal[1])<.07 or x>2.1: return 'ok',k/20,close,tr
        n=np.hypot(*(pl-[x,y]).T); i0=n.argmin(); q=np.where(n[i0:]>=look)[0]; c=pl[i0+q[0]] if len(q) else pl[-1]
        ex,ey=(c[0]-x)*np.cos(t)+(c[1]-y)*np.sin(t),-(c[0]-x)*np.sin(t)+(c[1]-y)*np.cos(t); L=np.hypot(ex,ey); ang=np.arctan2(ey,ex)
        if abs(ang)>.38: v,w=0,np.clip(.5*np.sign(ang),w0-.1,w0+.1)
        else:
            kap=2*ey/max(L*L,1e-6); v=vmax; r=abs(1/kap) if kap else 99
            if r<.9: v=max(.05,v*r/.9)
            g=np.hypot(x-goal[0],y-goal[1]); v=max(.04,min(v,v*g/.22)) if g<.22 else v; w=v*kap
        # RPP projects the arc until the carrot distance or tcol seconds
        if v>0: dt=R/v
        else: dt=2*np.arcsin(R/2/.274)/max(abs(w),.05)
        px,py,pt=x,y,t; T=0; col=False
        while T<tcol:
            T+=dt; px+=dt*v*np.cos(pt); py+=dt*v*np.sin(pt); pt+=dt*w
            if np.hypot(px-x,py-y)>L: break
            if hit(o,px,py,pt): col=True; break
        bad=bad+1 if col else 0; w0=0 if col else w; Qv.append((0,0) if col else (v,w)); v,w=Qv.pop(0); x+=v*.05*np.cos(t); y+=v*.05*np.sin(t); t+=w*.05
        close=min(close,min(D[int((y+a_[0]*np.sin(t)+a_[1]*np.cos(t)-oy)/R),int((x+a_[0]*np.cos(t)-a_[1]*np.sin(t)-ox)/R)] for a_ in F[::4]))
        tr.append((x,y,t))
        if bad>20*12: return 'STUCK (%.2f, %.2f)'%(x,y),k/20,close,tr
    return 'time',120,close,tr
if __name__=='__main__':
    import collections
    B=(1.73,1.83,.13,.35); g=(2.70,.57); errs=[(0,0),(.04,0),(-.04,0),(0,.04),(0,-.04)]; ths=np.radians(np.arange(-60,31,10))
    conf=[(v,l) for v in (.26,.18,.12) for l in (.26,.22,.20,.18,.15)]; jobs=[(v,l,1.5,.225,B,(1.51,.06,t),g,i,*e,2) for v,l in conf for e in errs for i,t in enumerate(ths)]
    with Pool(16) as p: out=p.map(run,jobs,chunksize=2)
    n=len(errs)*len(ths)
    for k,(v,l) in enumerate(conf): o=out[k*n:k*n+n]; print('speed %.2f look %.2f: stuck %2d of %d'%(v,l,sum(q[0]!='ok' for q in o),n), 'headings', sorted(collections.Counter(int(round(np.degrees(ths[i%len(ths)]))) for i,q in enumerate(o) if q[0]!='ok').items()))
