# Every goal of 2026-12-24 from the copied logs (pilog/): what stopped it, and where the robot really stood afterwards (start of the next goal).
import re,glob,time,math,json
def events():
    ev=[]
    for f in glob.glob('pilog/*.log'):
        for l in open(f,errors='replace'):
            m=re.match(r'\x00*\[(\w+)\] \[(\d+\.\d+)\] \[([^\]]+)\]: (.*)',l)
            if m: ev.append((float(m[2]),m[3],m[4].strip()))
    return sorted(ev)
def goals():
    out=[]; g=None
    for t,n,m in events():
        b=re.match(r'Begin navigating from current location \((\S+), (\S+)\) to \((\S+), (\S+)\)',m)
        if b:
            v=list(map(float,b.groups()))
            if g and g['end'] is None and t-g['t']<.05 and g['goal']==v[2:]: g['pre']=True; continue   # logged twice: once by the check, once by the preemption
            if g and g['end'] is None: g['end']='replaced'; g['t1']=t
            g=dict(t=t,start=v[:2],goal=v[2:],pre=False,end=None,t1=None,col=[],pat=0,zero=0,empty=0,plan=0,prog=0,go=[],mon=0); out.append(g); continue
        if g is None: continue
        if 'preemption request' in m: g['pre']=True
        if g['end'] and g['end']!='replaced': continue
        if 'detected collision' in m: g['col'].append(t)
        elif 'patience' in m and 'Abort' not in m: g['pat']+=1
        elif '0 poses' in m and 'Abort' not in m: g['zero']+=1
        elif 'follow is empty' in m: g['empty']+=1
        elif 'failed to plan' in m and 'Abort' not in m: g['plan']+=1
        elif 'Failed to make progress' in m and 'Abort' not in m: g['prog']+=1
        elif 'Received a goal, begin' in m: g['go'].append(t)
        elif 'Robot to approach' in m: g['mon']+=1
        elif n=='bt_navigator' and re.match('Goal (succeeded|failed|canceled)',m): g['end']=m.split()[1]; g['t1']=t
    return out
if __name__=='__main__':
    G=goals(); h=lambda t: time.strftime('%H:%M:%S',time.localtime(t))
    print('time     start          goal           end       after | first stop, stops, given up | 0 poses, empty path, no plan | then stood at, distance to this goal, to the goal before')
    for i,g in enumerate(G):
        n=G[i+1] if i+1<len(G) else None; p=G[i-1] if i else None
        d=lambda a,b: math.dist(a,b) if a and b else float('nan'); s=n and n['start']
        print(h(g['t']),'%5.2f %5.2f -> %5.2f %5.2f %-9s %4.0f s | %5s %3d %2d | %2d %2d %2d prog %d mon %d %s| %s %.2f %.2f'%(*g['start'],*g['goal'],g['end'],(g['t1'] or g['t'])-g['t'],'%.0f'%(g['col'][0]-g['t']) if g['col'] else '-',len(g['col']),g['pat'],g['zero'],g['empty'],g['plan'],g['prog'],g['mon'],'SENT WHILE DRIVING ' if g['pre'] else '',s,d(s,g['goal']),d(s,p and p['goal'])))
