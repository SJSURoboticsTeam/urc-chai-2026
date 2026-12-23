"""Exact can positions from red/silver blobs + depth over all frames of a run is overkill; use the standing frame: list every can-to-can opening and whether the 22.4 cm body fits."""
import os,sys; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paths import *
import json,numpy as np,itertools; from planner import *; from ground_pose import mount,CAM_X
cal=np.load(CAL+'calib.npz'); g=np.load(S+'grab8.npz'); K=g['K']; z=g['z']/1000.; z=np.where(z>0,1/np.maximum(1/np.maximum(z,1e-3)-float(cal['disp']),.1),0); p=np.array([-1.048,-.756,2.118]); T=mount(.105,float(cal['pitch']),float(cal['roll']))
px=((214,262),(275,260),(348,260),(402,252),(422,260),(469,254),(503,261),(540,256),(616,258)); C=[]
def dep(x,y): a=z[y-8:y+9,x-5:x+6]; return np.percentile(a[a>0],50)+.03
for x,y in px:
    d=dep(469,254) if x==402 else dep(x,y); u=409 if x==402 else x; r=T[:3,:3]@np.array([(u-K[0,2])/K[0,0]*d,(y-K[1,2])/K[1,1]*d,d])+T[:3,3]; c,s=np.cos(p[2]),np.sin(p[2]); C.append([c*r[0]-s*r[1]+p[0],s*r[0]+c*r[1]+p[1]])
C=np.array(C); print('cans',[(i+1,*c.round(2)) for i,c in enumerate(C)])
for i,j in itertools.combinations(range(9),2):
    d=np.hypot(*(C[i]-C[j])); m=(C[i]+C[j])/2
    if d<.75 and all(np.hypot(*(C[k]-m))>d/2 for k in range(9) if k not in(i,j)): print('opening %d-%d: %.0f cm clear between cans (body 22.4)'%(i+1,j+1,100*(d-.066)),'<-- fits, %.0f cm each side'%(50*(d-.066-.224)) if d-.066>.224 else '')
# fine 1 cm planning on exact circles + the static map
from scipy.ndimage import distance_transform_edt as edt; from scipy.sparse.csgraph import dijkstra
w=World(np.load(ATLAS+'living_room_grid.npz'),mount(.105)); w.L=np.load(S+'full2.npz')['L']; yy,xx=np.mgrid[.0:2.2:.01,-2.5:-.9:.01]; Q=np.stack([xx,yy],-1); dc=np.min([np.hypot(*(Q-c).transpose(2,0,1))-.033 for c in C],0); st=w.xy(np.argwhere(w.static|(w.blocked()&(np.min([np.hypot(*(w.xy(np.stack(np.meshgrid(np.arange(w.W),np.arange(w.H)),-1))-c).transpose(2,0,1)) for c in C],0)>.15)))[:,::-1]); from scipy.spatial import cKDTree; ds=cKDTree(st).query(Q)[0]-.02
from scipy.ndimage import label
a=lambda q:(int(round((q[1]-0)/.01)),int(round((q[0]+2.5)/.01))); 
for r in(.112,.12,.13,.14,.15,.16,.17,.18,.19,.2):
    f=(np.minimum(dc,ds)>r); f2=f.copy(); f2[:,int((-1.36+2.5)/.01):]&=(yy[:,int((-1.36+2.5)/.01):]<1.3)      # forbid going round the right-hand end
    l,_=label(f2); u=l[a((-1.3,.3))]; v=l[a((-2.2,1.6))]; print('half-width %.3f through the cans:'%r,'open' if u and u==v else 'closed',end=' | ')
print()
