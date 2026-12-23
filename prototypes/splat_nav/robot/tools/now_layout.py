"""Can positions in the current standing frame: red/silver columns whose depth stands out from the floor. usage: now_layout.py grab.npz x,ybase ..."""
import os,sys; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paths import *
import sys,json,numpy as np; from ground_pose import mount
cal=np.load(CAL+'calib.npz'); g=np.load(S+sys.argv[1]); K=g['K']; z=g['z']/1000.; z=np.where(z>0,1/np.maximum(1/np.maximum(z,1e-3)-float(cal['disp']),.1),0); p=np.array([float(v) for v in sys.argv[2].split(',')]); T=mount(.105,float(cal['pitch']),float(cal['roll'])); C=[]
for a in sys.argv[3:]:
    x,y=map(int,a.split(',')); q=z[y-8:y+9,x-4:x+5]; q=q[q>0]; d=np.median(q)+.03; r=T[:3,:3]@np.array([(x-K[0,2])/K[0,0]*d,(y-K[1,2])/K[1,1]*d,d])+T[:3,3]; c,s=np.cos(p[2]),np.sin(p[2]); C.append([c*r[0]-s*r[1]+p[0],s*r[0]+c*r[1]+p[1]])
C=np.array(C); json.dump(C.tolist(),open(S+'now.json','w')); print(C.round(2).tolist()); D=np.hypot(*(C[:,None]-C[None]).transpose(2,0,1))-.066
print('openings wider than the 22 cm body:',[(i+1,j+1,'%.0f cm'%(100*D[i,j])) for i in range(len(C)) for j in range(i+1,len(C)) if .24<D[i,j]<.7 and all(np.hypot(*(C[k]-(C[i]+C[j])/2))>(D[i,j]+.066)/2 for k in range(len(C)) if k not in(i,j))])
