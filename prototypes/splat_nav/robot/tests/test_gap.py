import os,sys; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paths import *
import numpy as np,time; from planner import *; from ground_pose import mount
cal=np.load(CAL+'calib.npz'); g=np.load(S+'grab2.npz'); z=g['z']/1000.; d=np.where(z>0,1/np.maximum(1/np.maximum(z,1e-3)-float(cal['disp']),.1),0); r=np.random.default_rng(0); p0=np.array([-1.238,-.707,2.089]); Lr=np.load(S+'splat_drive_map.npz')['L']
for hard in(.17,.15):
    World.HARD=hard
    for src in('simulated repeat','robot map'):
        n={'prm':0,'grid':0,None:0}; cl=[];T=[]
        for seed in range(12):
            w=World(np.load(ATLAS+'living_room_grid.npz'),mount(.105,float(cal['pitch']),float(cal['roll'])),seed=seed)
            if src=='robot map': w.L=Lr.copy()
            else:
                for k in range(40): w.observe(0,p0+r.normal(0,[.01,.01,.004]),d,g['K'])
            t=time.time(); P,e=w.plan(p0,[-2.72,2.5]); T.append(time.time()-t); n[w.how if P is not None else None]+=1
            if P is not None: _,_,D=w.costmap(p0); i=w.ij(P); cl.append(D[i[:,1],i[:,0]].min())
        print('margin',hard,src,n,'min clearance from path centre',round(min(cl),3) if cl else None,'plan ms',round(np.median(T)*1000))
