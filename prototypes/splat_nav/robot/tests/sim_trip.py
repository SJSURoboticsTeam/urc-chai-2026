import os,sys; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paths import *
import sys,numpy as np; from planner import *; from brain import step; from ground_pose import mount; from nav import wrap; from scipy.spatial import cKDTree
cal=np.load(CAL+'calib.npz'); m=np.load(S+'splat_drive_map.npz'); home=np.array([-1.238,-.707,2.089]); goal=np.array([-2.72,2.5]); face=np.array([-2.95,2.98])
cans=np.array([[c*r-s*l+home[0],s*r+c*l+home[1]] for r,l in((1.38,.22),(1.53,.09),(1.69,-.07),(1.68,-.19),(1.56,-.39),(1.97,-.69),(1.88,-.88)) for c,s in[(np.cos(home[2]),np.sin(home[2]))]])
bx,by=np.meshgrid(np.linspace(-.15,.17,17),np.linspace(-.107,.107,11)); body=np.stack([bx.ravel(),by.ravel()],1); res=[]
E=np.zeros((480,640)); K=np.array([[610.,0,320],[0,610,240],[0,0,1]])
def plan_keep(w,st,e,g,t): return step(w,dict(t=t,pose=e,now=e,d=E,K=K,goal=tuple(g),turning=True),st)
for seed in range(int(sys.argv[1]),int(sys.argv[1])+3):
    r=np.random.default_rng(seed); w=World(np.load(ATLAS+'living_room_grid.npz'),mount(.105),seed=seed); w.L=m['L'].copy(); st=w.xy(np.argwhere(w.blocked())[:,::-1]); near=np.hypot(*(st-home[:2]).T)>.45; tree=cKDTree(st[near]); x=home+[*r.normal(0,.03,2),r.normal(0,.03)]; bias=r.normal(0,.03,2); state='OUT'; path=None; st_=dict(path=None); t=0; mc=9; ms=9; vs=v=wz=0; dw=0
    while t<240 and state!='DONE':
        e=x+[*bias,0]+r.normal(0,[.01,.01,.006]); v=wz=0
        if state in('OUT','BACK'):
            g=goal if state=='OUT' else home[:2]
            if np.hypot(*(e[:2]-g))<.07: state='FACE' if state=='OUT' else 'ALIGN'; path=None
            else:
                r_=plan_keep(w,st_,e,g,t); path=r_['path']; why=r_['err']
                if path is None: state=f'NO ROUTE {why}'; break
                v,wz,_=follow(e,path)
        elif state in('FACE','ALIGN'):
            h=np.arctan2(*(face-e[:2])[::-1]) if state=='FACE' else home[2]; d=wrap(h-e[2]); wz=np.clip(1.2*d,-.4,.4)+np.sign(d)*.05
            if abs(d)<.06: wz=0; state='DWELL' if state=='FACE' else 'DONE'
        else:
            dw+=.1
            if dw>3: state='BACK'
        x=x+np.array([v*np.cos(x[2]),v*np.sin(x[2]),wz])*.1*[.95,.95,.9]; x[2]=wrap(x[2]); t+=.1; c,s=np.cos(x[2]),np.sin(x[2]); B=body@np.array([[c,s],[-s,c]])+x[:2]; mc=min(mc,cKDTree(cans).query(B)[0].min()-.033); ms=min(ms,tree.query(B)[0].min())
    sw=st_.get('switch',0); res.append((state,round(t),round(mc*100,1),round(ms*100,1),round(np.hypot(*(x[:2]-home[:2]))*100,1)))
for q in res: print('state %s  time %ss  closest body-to-can %.1fcm  to any mapped obstacle cell %.1fcm  back at start within %.1fcm'%q)
