"""Paired check of the final setting against T3_S30_W10: the same 13 drives, two replays each. Run in carto_bench with ROS sourced."""
import glob,re,subprocess,sys,os,numpy as np,concurrent.futures as cf
B=[f'arena_{x}_nr' for x in ('slow_pause5','turn_slow','tune','check','slow')]+['nav_'+x for x in ('N1_P_forward_s22','N1_P_forward_s23','N1_P_forward_s27','F1_070_P_forward_s27')]+[f'arena_lap_s{i}' for i in (14,15,16,17)]
def d(b):
    a=sorted(glob.glob(f'results/T3_S30_W10_{b}_docker_r[45].tf.npz'))[-1][8:-7]; L=[a,f'T3_S30_W10_{b}_docker_r6',f'T3a05_S30_W10_R025_{b}_docker_r5',f'T3a05_S30_W10_R025_{b}_docker_r6']
    t=subprocess.run([sys.executable,'-W','ignore','results/rescore/start_tf.py',b]+L,capture_output=True,text=True,check=True,env={**os.environ,'OMP_NUM_THREADS':'1'}).stdout
    return [list(map(float,x)) for x in re.findall(r' mean\s+([\d.]+) max\s+([\d.]+) cm',t)]
with cf.ThreadPoolExecutor(5) as p: D=np.array(list(p.map(d,B)))
m,w=D[:,:,0],D[:,:,1]
for b,x,y in zip(B,m,w): print(b.ljust(26),x,y)
print('means',m.mean(0).round(2),'worst',w.max(0)); o,n=m[:,:2].mean(1),m[:,2:].mean(1); q=n-o; print('two-run means old',o.mean().round(2),'new',n.mean().round(2),'diff',q.mean().round(2),'sd',q.std(ddof=1).round(2),'t',(q.mean()/(q.std(ddof=1)/len(q)**.5)).round(2),'new worse in',(q>0.05).sum())
print('repeat difference, typical',np.abs(m[:,0]-m[:,1]).mean().round(2),np.abs(m[:,2]-m[:,3]).mean().round(2))
rng=np.random.default_rng(0); s=np.sign(rng.random((100000,13))-.5); print('sign-flip p',(np.abs((s*q).mean(1))>=abs(q.mean())-1e-9).mean())
