import json,sys,collections,bisect
inp=sys.argv[1]; rep=sys.argv[2]
thr=[];plans={};motion=[];scan_rx=[]
for l in open(inp):
    r=json.loads(l);t=r['topic']
    if t=='/control/throttle_trace75':thr.append(r['data'])
    elif t=='/mission/trace75':
        d=json.loads(r['data']);plans[d['plan_seq']]=d
    elif t=='/vehicle/motion71':motion.append(r['data'])
targets={}
for l in open(rep):
    r=json.loads(l);targets[r['seq']]=r
print('throttle samples',len(thr),'plans',len(plans),'replay',len(targets))
# replay record fields
k0=next(iter(targets.values()));print('replay keys',list(k0.keys()))
print('out keys',list(k0.get('out',{}).keys())[:60] if isinstance(k0.get('out'),dict) else type(k0.get('out')))
# classify brake output samples (us < neutral) while vehicle had been driving
neutral=1500
ep=[];prev=False
for i,s in enumerate(thr):
    seq,mono,ros,us,auth=s
    b=us<neutral
    if b and not prev: ep.append(i)
    prev=b
print('brake episodes',len(ep))
cause=collections.Counter(); rows=[]
for i in ep:
    seq,mono,ros,us,auth=thr[i]
    seq=int(seq);p=plans.get(seq);r=targets.get(seq)
    tgt=r['target'] if r else None; reason=r['reason'] if r else None
    scan=p.get('scan_ros') if p else None
    age=(ros-scan)*1000 if scan else None
    plan_age=(mono-p['plan_sent'])*1000 if p else None
    n=0;j=i
    while j<len(thr) and thr[j][3]<neutral: n+=1;j+=1
    if tgt and tgt>0 and age is not None and age>300: c='plan_scan_age>300ms (target>0)'
    elif tgt and tgt>0: c='target>0 other auth fail'
    else: c='mission target 0: '+str(reason)
    cause[c]+=1
    rows.append((round(mono-thr[0][1],2),seq,tgt,reason,None if age is None else round(age,1),None if plan_age is None else round(plan_age,1),n))
for r in rows: print(r)
print(cause)
