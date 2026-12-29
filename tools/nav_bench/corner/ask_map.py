# Numbered map of the narrow places, to ask the user which ones they mean.
import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
plt.rcParams['font.family']='Noto Sans CJK JP'
d=np.load('look_gap.npz'); m=d['map']; R,ox,oy=d['map_i']; H,W=m.shape
im=np.where(m<0,.88,np.where(m>60,.1,1.))
P=[(1,-.45,.25,2.94,3.33),(2,2.55,3.97,2.94,3.33),(3,-.45,.25,1.10,1.45),(4,1.08,1.75,1.50,1.92),(5,1.80,2.47,1.08,1.43),(6,3.28,3.98,1.47,1.88),(7,-.45,1.0,-.37,0.),(8,3.25,3.93,-.40,0.)]
fig,ax=plt.subplots(figsize=(9,7.6),dpi=110); ax.imshow(im,cmap='gray',origin='lower',extent=[ox,ox+W*R,oy,oy+H*R],vmin=0,vmax=1)
for n,x0,x1,y0,y1 in P:
    ax.add_patch(Rectangle((x0,y0),x1-x0,y1-y0,color='#257de0',alpha=.22,lw=0)); ax.text((x0+x1)/2,(y0+y1)/2,str(n),ha='center',va='center',fontsize=20,weight='bold',color='#191919')
ax.set_xlim(-.7,4.2); ax.set_ylim(-.6,3.55); ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)'); ax.set_title('들어갔다 못 나온 곳은 몇 번입니까?',fontsize=15); [s.set_visible(False) for s in ax.spines.values()]
fig.tight_layout(); fig.savefig('places.png')
