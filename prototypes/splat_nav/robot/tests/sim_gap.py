"""Round trip in simulation with what the real robot has: 0.3 s command delay, ramped speeds, speed error, slowly varying pose error, 4 cm obstacle cells. Reports true body-to-can gap."""
import os,sys; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paths import *
import sys,numpy as np; from planner import *; from brain import step; from ground_pose import mount; from safety import safe,gap
wrap=lambda a:(a+np.pi)%(2*np.pi)-np.pi; new=sys.argv[1]=='new'; LAY=dict(before=[[-2.08,.39],[-2.04,.58],[-1.98,.8],[-1.87,.85],[-1.63,.85],[-1.58,1.36],[-1.36,1.38]],after=[[-2.08,.4],[-2.04,.58],[-1.97,.79],[-1.87,.85],[-1.81,.97],[-1.77,1.43],[-1.57,1.36],[-1.35,1.39]],trip2=[[-2.1,.39],[-2.06,.57],[-1.93,.71],[-1.98,1.22],[-1.75,.77],[-1.81,1.32],[-1.57,.83],[-1.59,1.35],[-1.37,1.34]])
import os,json
if os.path.exists(S+'now.json'): LAY['now']=json.load(open(S+'now.json'))

home=np.array([-1.07,-.799,2.099]); goal=np.array([-2.72,2.5]); face=np.array([-2.95,2.98]); E=np.zeros((480,640)); K=np.array([[610.,0,320],[0,610,240],[0,0,1]]); th=np.linspace(0,2*np.pi,24,endpoint=False)
for lay in sys.argv[2].split(','):
  C=np.array(LAY[lay]); ring=np.concatenate([c+.033*np.stack([np.cos(th),np.sin(th)],1) for c in C]+[C])
  for seed in map(int,sys.argv[3].split(',')):
    r=np.random.default_rng(seed); w=World(np.load(ATLAS+'living_room_grid.npz'),mount(.105),seed=seed); i=w.ij(ring+r.normal(0,.008,ring.shape)); w.L[i[:,1],i[:,0]]=4; x=home+r.normal(0,[.03,.03,.03]); err=np.zeros(3); sc=r.uniform(.95,1.3); q=[(0.,0.)]*3; act=np.zeros(2); st=dict(path=None); state='OUT'; t=dw=0; mg=9; at=None; res=None; thru=False; stuck=0
    while t<230 and state not in('DONE','ABORT'):
        err=.97*err+r.normal(0,[.006,.006,.004]); e=x+err; u=(0.,0.); g=goal if state=='OUT' else home[:2]
        if state in('OUT','BACK'):
            if res is None or int(round(t*10))%3==0: res=step(w,dict(t=t,pose=e,now=e,d=E,K=K,goal=tuple(g),turning=True),st)
            if np.hypot(*(e[:2]-g))<.07: state='FACE' if state=='OUT' else 'ALIGN'; res=None
            elif res['path'] is not None:
                v,wz,_=follow(e,res['path'],.12) if new else follow(e,res['path'],.12,look=.28); u=(v,wz)
                if new: u,_,_=safe(e,u,q,res['near'])
        elif state in('FACE','ALIGN'):
            d=wrap((np.arctan2(*(face-e[:2])[::-1]) if state=='FACE' else home[2])-e[2])
            if abs(d)<.06: state='DWELL' if state=='FACE' else 'DONE'
            else: u=(0.,float(np.clip(1.2*d,-.3,.3)+np.sign(d)*.05))
        else:
            dw+=.1
            if dw>3: state='BACK'; res=None
        stuck=stuck+.1 if u==(0.,0.) and state in('OUT','BACK') else 0
        if stuck>30: state='ABORT'
        q.append(tuple(u)); act+=np.clip(np.array(q[-4])-act,[-.03,-.12],[.03,.12]); x=x+np.array([act[0]*sc*np.cos(x[2]),act[0]*sc*np.sin(x[2]),act[1]])*.1; x[2]=wrap(x[2]); t+=.1; b=gap(x,C)-.033
        if b<mg: mg=b; at=(state,round(t,1))
        thru|=state=='OUT' and x[0]<-1.42 and .75<x[1]<1.4
    print(sys.argv[1],lay,seed,state,'%ds'%t,'closest body-to-can %.1f cm'%(100*mg),at,'out through the gap' if thru else 'out around the end',flush=True)
