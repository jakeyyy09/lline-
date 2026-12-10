import json,sys,numpy as np
inp=sys.argv[1]
plans=[];scans=[];thr=[];lanes=[]
for l in open(inp):
    r=json.loads(l);t=r['topic']
    if t=='/mission/trace75':
        d=json.loads(r['data']);d['rx']=r['received'];plans.append(d)
    elif t=='/control/throttle_trace75':thr.append(r['data'])
    elif t=='/lane/control_bundle':
        d=json.loads(r['data']);lanes.append((r['received'],d.get('publish_t'),d.get('frame_t'),d.get('capture_ros70')))
def st(a):
    a=np.asarray([x for x in a if x is not None and np.isfinite(x)])
    return f"n={len(a)} mean={a.mean():.1f} med={np.median(a):.1f} p95={np.percentile(a,95):.1f} p99={np.percentile(a,99):.1f} max={a.max():.1f}" if len(a) else 'n=0'
t0=thr[0][1]
P=[p for p in plans if p.get('scan_ros')]
iv=np.diff([p['tick_start'] for p in plans])*1000
print('mission tick interval ms',st(iv))
print('mission tick->plan_sent ms',st([(p['plan_sent']-p['tick_start'])*1000 for p in plans]))
# scan age at plan time: need ros now at plan; approximate using safety78_age_ms
print('safety78 scan age at plan ms',st([p.get('safety78_age_ms') for p in P]))
for name,lo,hi in (('normal lane 20-40s',20,40),('crosswalk approach 42-46s',42,46.2),('obstacle 55-70s',55,70)):
    sel=[p for p in P if lo<=p['tick_start']-t0<=hi]
    print(name,'| tick iv',st(np.diff([p['tick_start'] for p in sel])*1000),'| scan age',st([p.get('safety78_age_ms') for p in sel]),'| witness ms',st([p.get('witness_ms75') for p in sel]))
# controller-side age: ros(stamp at controller tick) - plan scan_ros
bys={p['plan_seq']:p for p in P}
ages=[(s[2]-bys[int(s[0])]['scan_ros'])*1000 for s in thr if int(s[0]) in bys]
print('controller-side scan age ms',st(ages),' >300:',sum(a>300 for a in ages))
