"""Footprint check: roll the whole body (corners included) forward along a command and measure the gap to every known obstacle."""
import numpy as np
FRONT,REAR,HALF=.175,-.15,.112                     # measured from the turn pivot, wheels and camera included
def gap(pose,P):                                   # signed-ish distance body rectangle -> points (negative = inside)
    c,s=np.cos(pose[2]),np.sin(pose[2]); q=(P-pose[:2])@np.array([[c,-s],[s,c]]); dx=np.maximum(REAR-q[:,0],q[:,0]-FRONT); dy=np.abs(q[:,1])-HALF; o=np.hypot(np.maximum(dx,0),np.maximum(dy,0)); return float(np.where(o>0,o,np.maximum(dx,dy)).min())
def roll(pose,seq,dt=.1):
    x=np.array(pose,float); out=[]
    for v,w in seq: x=x+[v*np.cos(x[2])*dt,v*np.sin(x[2])*dt,w*dt]; out.append(x.copy())
    return out
def safe(pose,want,prev,P,margin=.055,lag=3,hor=10):
    """want=(v,w) from the path follower, prev=commands already sent and still taking effect. -> (v,w), gap, changed. Never picks a command that brings the body within `margin`, unless it only moves away."""
    P=P[np.hypot(*(P-pose[:2]).T)<.75] if len(P) else P
    if not len(P): return want,9.,False
    pre=list(prev)[-lag:]; now=gap(pose,P); best=None
    for v in dict.fromkeys((want[0],want[0]*.5,0.)):
        for w in dict.fromkeys((want[1],want[1]*.5,0.,-.2,.2,-.35,.35)):
            if v==0 and w==0: continue
            G=[gap(x,P) for x in roll(pose,pre+[(v,w)]*hor)[::2]]; g=min(G); ok=g>=margin or (g>=now-.002 and G[-1]>=now+(.01 if v else 0.))
            if ok:
                c=abs(w-want[1])+4*(want[0]-v)+(.6 if w*want[1]<0 else 0)
                if best is None or c<best[0]: best=(c,(v,w),g)
    if best is None: return (0.,0.),now,True
    if best[2]<.10 and best[1][0]>.07: best=(best[0],(.07,best[1][1]*.07/best[1][0]),best[2])      # creep in tight spots, same curvature
    return best[1],best[2],best[1]!=tuple(want)
