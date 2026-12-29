# Draw recorded stops: python3 see.py out.png stops/a.npz stops/b.npz ... Map (black), marks of the near map (red), scan (blue), plan (green), body with 1 cm padding.
import sys, numpy as np, math, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from scipy.ndimage import distance_transform_edt as edt
F=sys.argv[2:]; M=None
import os
from PIL import Image
W=np.flipud(np.array(Image.open(os.path.expanduser('~/maps/arena_real_1.pgm')).convert('L')))<90; R,ox,oy=.025,-2.05,-.671; D=edt(~W)*R
c=min(4,len(F)); r=(len(F)+c-1)//c; fig,ax=plt.subplots(r,c,figsize=(5.2*c,5.4*r),squeeze=False)
for a in ax.flat: a.axis('off')
for a,f in zip(ax.flat,F):
    d=np.load(f,allow_pickle=True); x,y,t=d['map_base_footprint']; tx,ty,th=d['map_odom']; co,si=np.cos(t),np.sin(t)
    a.axis('on'); j,i=np.where(W); a.plot(ox+(i+.5)*R,oy+(j+.5)*R,'s',c='k',ms=4)
    L=d['loc']; l,lx,ly=d['loc_i']; j,i=np.where(L>=100); X,Y=lx+(i+.5)*l,ly+(j+.5)*l; mx,my=tx+np.cos(th)*X-np.sin(th)*Y,ty+np.sin(th)*X+np.cos(th)*Y; a.plot(mx,my,'s',c='#ec4647',ms=3.2,alpha=.7)
    v=d['r']; an=d['a'][0]+d['a'][1]*np.arange(len(v)); ok=(v>.12)&(v<3.5); sx,sy=x-.024*co,y-.024*si; px,py=sx+v*np.cos(an+t),sy+v*np.sin(an+t); a.plot(px[ok],py[ok],'.',c='#257de0',ms=4)
    if 'plan' in d.files and len(d['plan']): a.plot(*d['plan'].T,c='#008a17',lw=2)
    B=np.array([[.135,.17],[.135,-.17],[-.215,-.17],[-.215,.17],[.135,.17]]); a.plot(x+B[:,0]*co-B[:,1]*si,y+B[:,0]*si+B[:,1]*co,c='#f47230',lw=2); a.annotate('',(x+.25*co,y+.25*si),(x,y),arrowprops=dict(arrowstyle='->',color='#f47230',lw=2))
    bx,by=co*(mx-x)+si*(my-y),-si*(mx-x)+co*(my-y); q=np.maximum(np.maximum(bx-.125,-.205-bx),np.abs(by)-.16); k=q.argsort()[:3]
    wall=D[((my-oy)/R).astype(int).clip(0,W.shape[0]-1),((mx-ox)/R).astype(int).clip(0,W.shape[1]-1)]
    near=np.hypot(mx-x,my-y)<.6; e=D[((py[ok]-oy)/R).astype(int).clip(0,W.shape[0]-1),((px[ok]-ox)/R).astype(int).clip(0,W.shape[1]-1)]
    print(os.path.basename(f),str(d['why'])[:60],'pose %.2f %.2f %.0f deg'%(x,y,math.degrees(t)),'nearest marks (robot frame, gap to body cm):',[(round(bx[n],2),round(by[n],2),round(100*q[n],1),'wall' if wall[n]<.08 else 'NOT ON MAP') for n in k],'marks within 60 cm not on map:',int((near&(wall>.08)).sum()),'scan-to-map median %.3f, 90%% %.3f'%(np.median(e),np.percentile(e,90)))
    a.set_xlim(x-.9,x+.9); a.set_ylim(y-.9,y+.9); a.set_aspect('equal'); a.set_title(os.path.basename(f)+' '+str(d['why'])[:34],fontsize=9)
fig.tight_layout(); fig.savefig(sys.argv[1],dpi=65)
