# why.png: the recorded moment on the real robot (left) and what each setting changes in the lab (right). python3 why.py
import numpy as np, math, glob, ast, collections, os, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.patches import Wedge
from PIL import Image
plt.rcParams.update({'font.family':'Noto Sans CJK JP','font.size':12,'axes.unicode_minus':False}); INK,SUB,BLUE,RED,GRAY='#191919','#666666','#257de0','#ec4647','#c9c9c9'
fig,(a,b)=plt.subplots(1,2,figsize=(14,6.4),dpi=110,gridspec_kw=dict(width_ratios=[1,1.05]))
d=np.load('stops/165119.npz',allow_pickle=True); x,y,t=d['map_base_footprint']; tx,ty,th=d['map_odom']; c,s=math.cos(t),math.sin(t)
W=np.flipud(np.array(Image.open(os.path.expanduser('~/maps/arena_real_1.pgm')).convert('L')))<90; R,ox,oy=.025,-2.05,-.671; j,i=np.where(W); a.scatter(ox+(i+.5)*R,oy+(j+.5)*R,marker='s',s=34,c=INK,lw=0)
a.add_patch(Wedge((x-.024*c,y-.024*s),.62,math.degrees(t)+138,math.degrees(t)+204,color=GRAY,alpha=.55,lw=0))
B=np.array([[.125,.16],[.125,-.16],[-.205,-.16],[-.205,.16]]); a.fill(x+B[:,0]*c-B[:,1]*s,y+B[:,0]*s+B[:,1]*c,fc='#dbe9fb',ec=BLUE,lw=2)
q=np.linspace(0,2*math.pi,200); a.plot(x+.274*np.cos(q),y+.274*np.sin(q),ls=(0,(4,3)),c=BLUE,lw=1.4); a.annotate('',(x+.22*c,y+.22*s),(x,y),arrowprops=dict(arrowstyle='-|>',color=BLUE,lw=2))
g=(-.232,.053); gx,gy=x+g[0]*c-g[1]*s,y+g[0]*s+g[1]*c; a.scatter([gx],[gy],marker='s',s=95,c=RED,zorder=5,ec='white',lw=1)
a.annotate('가짜 점 하나\n(2.5cm 칸)',(gx,gy),(.40,2.80),fontsize=13,weight='bold',color=INK,arrowprops=dict(arrowstyle='-',color=INK,lw=1.2),va='center'); a.text(.33,3.14,'회색: 팔에 가려\n못 보는 뒤쪽',color=SUB,fontsize=11,va='center')
a.text(-.40,2.60,'점선: 제자리에서 돌 때 필요한 자리',color=SUB,fontsize=11); a.set_xlim(-.55,.75); a.set_ylim(2.5,3.45); a.set_aspect('equal'); a.set_title('실제 로봇이 1번 칸에서 멈춘 순간 (16:51)',fontsize=14,loc='left',color=INK); a.set_xticks([]); a.set_yticks([]); [v.set_visible(False) for v in a.spines.values()]
N={'now':'16:43 설정 그대로','inf03':'임플레이션 0.7 → 0.3m','local0':'몸통 여유 1 → 0cm','clear':'막히면 근처 지도 지우기','rear':'라이다 뒤쪽 거르기'}; Q=collections.defaultdict(list)
for v in N:
    for f in glob.glob(f'out/slit_{v}_*.txt'): Q[v]+=[ast.literal_eval(l) for l in open(f) if l.startswith("{'bay")]
    if v=='rear':
        for f in glob.glob('out/slit_fix_*.txt'): Q[v]+=[ast.literal_eval(l) for l in open(f) if l.startswith("{'bay")]
rate={v:100*np.mean([q['stops_in']['collision']+q['stops_out']['collision']>0 for q in Q[v]]) for v in N}; k=list(N)[::-1]
b.barh(range(len(k)),[rate[v] for v in k],height=.52,color=[BLUE if v=='rear' else '#9a9a9a' for v in k])
for n,v in enumerate(k): m=sum(q['stops_in']['collision']+q['stops_out']['collision']>0 for q in Q[v]); b.text(rate[v]+1.5,n,f'{m} / {len(Q[v])}번',va='center',color=INK,weight='bold' if v=='rear' else 'normal')
b.set_yticks(range(len(k)),[N[v] for v in k],color=INK); b.set_xlim(0,max(rate.values())*1.3+5); b.set_xticks([]); b.tick_params(length=0); [v.set_visible(False) for v in b.spines.values()]; b.axvline(0,c=GRAY,lw=1)
b.set_title('구석에 들어갔다 나오는 동안 한 번이라도 멈춘 횟수\n(PC 시험: 실제 Nav2 + 팔 틈새의 가짜 점)',fontsize=14,loc='left',color=INK)
fig.tight_layout(w_pad=3); fig.savefig('why.png'); print({v:(round(rate[v]),len(Q[v])) for v in N})
