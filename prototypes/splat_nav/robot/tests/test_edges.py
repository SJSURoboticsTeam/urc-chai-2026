import os,sys; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paths import *
import json,numpy as np; from planner import *; from ground_pose import mount; from scipy.cluster.hierarchy import fcluster,linkage
cal=np.load(CAL+'calib.npz'); keep=World.solid
for f,p in(('grab8.npz',[-1.045,-.754,2.119]),('grab7.npz',[-1.044,-.765,2.119]),('grab6.npz',[-1.383,.006,1.837])):
    g=np.load(S+f); z=g['z']/1000.; d=np.where(z>0,1/np.maximum(1/np.maximum(z,1e-3)-float(cal['disp']),.1),0)
    for nm in('without','with'):
        World.solid=staticmethod(keep) if nm=='with' else staticmethod(lambda d,st=4:np.ones(d[2::st,2::st].shape,bool)); w=World(np.load(ATLAS+'living_room_grid.npz'),mount(.105,float(cal['pitch']),float(cal['roll']))); r=np.random.default_rng(0)
        for k in range(40): w.observe(0,np.array(p)+r.normal(0,[.008,.008,.003]),d,g['K'])
        X=w.xy(np.argwhere(w.blocked()&~w.static)[:,::-1]); X=X[(X[:,0]>-2.3)&(X[:,0]<-1.2)&(X[:,1]>.2)&(X[:,1]<1.95)]; c=fcluster(linkage(X,'single'),.075,'distance'); P,e=w.plan(p,[-2.72,2.5]); print(f,nm,'edge filter | blobs',[(X[c==k].mean(0).round(2).tolist(),int((c==k).sum())) for k in np.unique(c)],'| route',None if P is None else round(float(np.hypot(*np.diff(P,axis=0).T).sum()),2))
