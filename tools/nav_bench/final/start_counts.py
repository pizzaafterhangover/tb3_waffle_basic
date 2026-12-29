import json,glob,collections,os,sys
C=collections.defaultdict(lambda:[0,0,collections.Counter()])
for f in glob.glob(sys.argv[1]+'/results*/*.stack*.json'):
    try: d=json.load(open(f))
    except Exception: continue
    if 'launch' not in d: continue
    n=os.path.basename(f); bad='.failed' in n; k=(d.get('host'),'one process' if d['launch'].get('composition') else 'apart','amcl' if d['launch'].get('amcl') else 'slam', 'servers %s'%(d['launch'].get('servers') if not isinstance(d['launch'].get('servers'),list) else len(d['launch']['servers'])))
    if bad:
        if 'did not become active' in d.get('status',''): C[k][1]+=1; C[k][2][d['id']]+=1
    else: C[k][0]+=1
for k,v in sorted(C.items(),key=str): print(k,'started',v[0],'stuck',v[1],dict(v[2]))
