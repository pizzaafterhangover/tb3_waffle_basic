# On the recorded near maps: is the turn refused, and which marks refuse it? Then the same without the marks the lidar cannot see now (behind the arm, 141-202 deg).
# Same check as RPP 1.5.x: body with 1 cm padding, 1.5 s ahead at 0.5 rad/s, then the whole turn to the goal heading.
import glob, math, sys, numpy as np
GOALS=[(3.60,-.03,1.585),(3.63,1.83,1.553),(-.092,2.984,-1.551),(-.095,1.09,-1.576)]
B=np.array([[u,v] for u in np.linspace(-.215,.135,40) for v in (-.17,.17)]+[[u,v] for u in (-.215,.135) for v in np.linspace(-.17,.17,40)])
def blockers(L,l,lx,ly,x,y,t,sign,total,drop=None):
    M=L>=100; j,i=np.where(M); X,Y=lx+(i+.5)*l,ly+(j+.5)*l; dx,dy=X-x,Y-y; bx,by=np.cos(t)*dx+np.sin(t)*dy,-np.sin(t)*dx+np.cos(t)*dy
    if drop is not None: k=drop(bx,by); M=M.copy(); M[j[k],i[k]]=False
    hit=set()
    for a in np.arange(0,total+.01,math.radians(2)):
        h=t+sign*a; c,s=np.cos(h),np.sin(h); J=((y+B[:,0]*s+B[:,1]*c-ly)/l).astype(int); I=((x+B[:,0]*c-B[:,1]*s-lx)/l).astype(int); k=M[J.clip(0,M.shape[0]-1),I.clip(0,M.shape[1]-1)]
        hit|=set(zip(J[k],I[k]))
    out=[]
    for J,I in hit: dx,dy=lx+(I+.5)*l-x,ly+(J+.5)*l-y; out.append((round(np.cos(t)*dx+np.sin(t)*dy,3),round(-np.sin(t)*dx+np.cos(t)*dy,3)))
    return sorted(out)
unseen=lambda bx,by:(lambda a:(a>138)&(a<204))(np.degrees(np.arctan2(by,bx+.024))%360)
if __name__=='__main__':
    for f in sys.argv[1:] or sorted(glob.glob('stops/*.npz')):
        d=np.load(f,allow_pickle=True)
        if 'collision' not in str(d['why']): continue
        x,y,t=d['odom_base_footprint']; m=d['map_base_footprint']; g=min(GOALS,key=lambda g:math.dist(g[:2],m[:2]))
        if math.dist(g[:2],m[:2])>.12: print(f[-10:-4],'driving, not turning at a goal'); continue
        turn=math.remainder(g[2]-m[2],2*math.pi); L=d['loc']; l,lx,ly=d['loc_i']; a=blockers(L,l,lx,ly,x,y,t,np.sign(turn),abs(turn)); b=blockers(L,l,lx,ly,x,y,t,np.sign(turn),abs(turn),unseen)
        print(f[-10:-4],'turn left %.0f deg'%math.degrees(turn),'| cells that refuse it',a,'| without the marks behind the arm',b)
