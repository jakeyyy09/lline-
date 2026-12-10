"""Offline only: register Run78A LiDAR scans and lane observations into an odometry world frame."""
import json,sys,numpy as np
base=sys.argv[1]; out=sys.argv[2]
mot=[];lanes=[]
for l in open(base+'/replay/inputs71.jsonl'):
    r=json.loads(l)
    if r['topic']=='/vehicle/motion71':mot.append(r['data'])
    elif r['topic']=='/lane/road_bundle':
        d=json.loads(r['data']);lanes.append((d['capture_ros70'],d.get('observed45',[])))
M=np.array(mot);M=M[np.argsort(M[:,1])]
st,odo,X,Y,H=M[:,1],M[:,3],M[:,4],M[:,5],M[:,6]
def pose(t):
    if t<st[0] or t>st[-1]:return None
    return np.interp(t,st,X),np.interp(t,st,Y),np.interp(t,st,np.unwrap(H)),np.interp(t,st,odo)
import csv
stamps=list(csv.DictReader(open(base+'/ctrl/scan_stamps71.csv')))
pts=[];scans=[]
with open(base+'/ctrl/scan.csv') as f:
    for i,line in enumerate(f):
        v=line.strip().split(',')
        if i>=len(stamps) or len(v)<4:continue
        a0,da=float(v[1]),float(v[2]);rg=np.array([float(x) for x in v[3:] if x!=''])/1000.
        s=stamps[i];t=float(s['ros_stamp'])+0.5*float(s['scan_time'])
        p=pose(t)
        if p is None:continue
        a=a0+da*np.arange(len(rg));ok=(rg>0.05)&(rg<3.0)
        lx=0.17+rg[ok]*np.cos(a[ok]+np.pi);ly=rg[ok]*np.sin(a[ok]+np.pi)
        c,sn=np.cos(p[2]),np.sin(p[2])
        wx=p[0]+c*lx-sn*ly;wy=p[1]+sn*lx+c*ly
        scans.append(dict(t=t,odo=p[3],pose=p[:3],n=int(ok.sum())))
        pts.append(np.column_stack([wx,wy,np.full(len(wx),p[3])]))
P=np.vstack(pts)
L=[]
for t,obs in lanes:
    p=pose(t)
    if p is None:continue
    c,sn=np.cos(p[2]),np.sin(p[2])
    for o in obs:
        q=np.asarray(o['xy']);
        if q.ndim!=2 or len(q)<2:continue
        L.append(dict(kind=o['kind'],odo=p[3],xy=np.column_stack([p[0]+c*q[:,0]-sn*q[:,1],p[1]+sn*q[:,0]+c*q[:,1]]).tolist()))
np.savez_compressed(out,points=P,traj=np.column_stack([st,odo,X,Y,H]))
json.dump(L,open(out.replace('.npz','_lanes.json'),'w'))
print('scans',len(scans),'points',len(P),'lane obs',len(L),'odo range',odo.min(),odo.max())
