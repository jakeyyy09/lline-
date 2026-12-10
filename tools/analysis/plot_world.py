import json,sys,numpy as np,matplotlib
matplotlib.use('Agg');import matplotlib.pyplot as plt
w=np.load(sys.argv[1]);L=json.load(open(sys.argv[1].replace('.npz','_lanes.json')))
lo,hi=float(sys.argv[3]),float(sys.argv[4])
P=w['points'];T=w['traj']
sel=(P[:,2]>=lo)&(P[:,2]<=hi);tr=(T[:,1]>=lo-0.5)&(T[:,1]<=hi+0.5)
fig,ax=plt.subplots(figsize=(12,12))
ax.scatter(P[sel,0],P[sel,1],s=0.3,c='k',alpha=0.15)
for o in L:
    if lo<=o['odo']<=hi:
        q=np.array(o['xy']);ax.plot(q[:,0],q[:,1],'-',lw=0.4,c='orange' if o['kind']=='Y' else 'c',alpha=0.4)
ax.plot(T[tr,2],T[tr,3],'r-',lw=1.5)
for k in range(int(lo),int(hi)+1):
    i=np.argmin(abs(T[:,1]-k));ax.annotate(f'{k}m',(T[i,2],T[i,3]),color='r')
ax.set_aspect('equal');ax.grid(True)
x0,x1=T[tr,2].min()-1.2,T[tr,2].max()+1.2;y0,y1=T[tr,3].min()-1.2,T[tr,3].max()+1.2
ax.set_xlim(x0,x1);ax.set_ylim(y0,y1);plt.savefig(sys.argv[2],dpi=110)
