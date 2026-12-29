import glob,os,re,time
L=os.path.expanduser('~/.ros/log/'); t0=time.mktime(time.strptime('2026-12-24 14:58','%Y-%m-%d %H:%M')); ev=[]
for f in glob.glob(L+'bt_navigator_*.log')+glob.glob(L+'controller_server_*.log')+glob.glob(L+'planner_server_*.log')+glob.glob(L+'collision_monitor_*.log'):
    if os.path.getmtime(f)<t0: continue
    for l in open(f,errors='replace'):
        m=re.match(r'\[(\w+)\] \[(\d+\.\d+)\] \[([^\]]+)\]: (.*)',l)
        if m and float(m[2])>=t0: ev.append((float(m[2]),m[1],m[3],m[4].strip()))
ev.sort(); goal=None; cnt={}
def flush(end,t):
    if goal: print(time.strftime('%T',time.localtime(goal[0])),goal[1][:95],'|',end,'%.0f s'%(t-goal[0]),'|',', '.join('%dx %s'%(v,k) for k,v in sorted(cnt.items(),key=lambda q:-q[1])[:5]))
for t,s,n,m in ev:
    if 'Begin navigating' in m: flush('replaced',t); goal=(t,re.sub(r'Begin navigating from current location ','',m)); cnt={}
    elif re.search('Goal succeeded|Goal failed|Goal canceled',m) and n=='bt_navigator': flush(m[:16],t); goal=None
    elif s in('WARN','ERROR') or 'Robot to' in m: k=n[:18]+': '+re.sub(r'-?\d+\.\d+','#',m)[:75]; cnt[k]=cnt.get(k,0)+1
flush('open',time.time())
