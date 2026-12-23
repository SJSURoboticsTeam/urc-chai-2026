import os,sys; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paths import *
from planner import *; import cv2,time; from ground_pose import mount
cal=np.load(CAL+'calib.npz'); w=World(np.load(ATLAS+'living_room_grid.npz'),mount(.105,float(cal['pitch']),float(cal['roll']))); g=np.load(S+'grab.npz'); p=np.array([-1.208,-.712,2.093]); z=g['z']/1000.; d=np.where(z>0,1/np.maximum(1/np.maximum(z,1e-3)-float(cal['disp']),.1),0); goal=np.array([-2.72,2.5])
def draw(paths,fn):
    I=np.full((w.H,w.W,3),40,np.uint8); I[w.floor]=(120,120,120); I[w.static]=(80,200,255); I[w.blocked()&~w.static]=(60,60,255); I[w.static&~w.blocked()]=(120,170,120)
    I=cv2.resize(I,None,fx=6,fy=6,interpolation=cv2.INTER_NEAREST); q=lambda x:tuple(int(v) for v in (np.asarray(x)-w.lo)/w.rs*6)
    for P,c in paths:
        for a,b in zip(P[:-1],P[1:]): cv2.line(I,q(a),q(b),c,2)
    cv2.arrowedLine(I,q(p[:2]),q(p[:2]+.3*np.array([np.cos(p[2]),np.sin(p[2])])),(0,0,255),3); cv2.circle(I,q(goal),6,(0,255,0),2); cv2.circle(I,q((-2.95,2.98)),5,(255,0,255),-1); cv2.imwrite(fn,I[::-1])
A,e=w.plan(p,goal); print('map only:',None if A is None else (len(A),round(e,2)),e)
t=time.time()
for k in range(6): w.observe(k*.1,p,d,g['K'])
t1=time.time(); B,e2=w.plan(p,goal); print('observe ms',round((t1-t)/6*1000),'plan ms',round((time.time()-t1)*1000),'with cans:',None if B is None else (len(B),round(e2,2)),e2,'| depth valid lower half',round(w.valid,2),'corridor clear',w.corridor_clear())
print('new obstacle cells',(w.blocked()&~w.static).sum(),'cleared',(w.static&~w.blocked()).sum()); draw([x for x in((A,(255,255,0)),(B,(0,255,0))) if x[0] is not None],S+'plan.png')
