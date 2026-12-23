import os,sys; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paths import *
import sys; sys.path.insert(0,'../src'); from common import *; import vps_client as v; from core import *; from localize import *; from ground_pose import *; import json
def cans(f,px,name):
    g=np.load(S+f); K=g['K']; z=g['z']/1000.; z=np.where(z>0,1/np.maximum(1/np.maximum(z,1e-3)-float(v.cal['disp']),.1),0); p,s,_=v.fix(g['im'],g['z'],K,None); print(name,'pose',p.round(3),s); R=[]
    for x,y in px:
        a=z[y-8:y+9,x-5:x+6]; d=np.median(a[a>0])+.03; r=v.Tbc[:3,:3]@np.array([(x-K[0,2])/K[0,0]*d,(y-K[1,2])/K[1,1]*d,d])+v.Tbc[:3,3]; c,q=np.cos(p[2]),np.sin(p[2]); R.append([c*r[0]-q*r[1]+p[0],q*r[0]+c*r[1]+p[1]])
    return np.array(R)
B=cans('grab2.npz',((225,262),(286,260),(349,260),(392,260),(479,262),(539,258),(615,260)),'before'); M=cans('grab6.npz',((67,268),(162,268),(338,270),(422,255),(543,260)),'just before the drive (5 in view)')
A=cans('grab7.npz',((222,262),(285,260),(350,258),(393,258),(428,257),(490,254),(547,256),(625,257)),'after')
print('before\n',B.round(2)); print('mid\n',M.round(2)); print('after\n',A.round(2)); L=[q for q in json.load(open(S+'full1.json'))['log'] if q['pose']]; P=np.array([q['pose'] for q in L]); st=np.array([q['state'] for q in L])
bx,by=np.meshgrid(np.linspace(-.15,.17,17),np.linspace(-.107,.107,11)); body=np.stack([bx.ravel(),by.ravel()],1)
for nm,X in(('before',B),('mid',M),('after',A)):
    for i,c in enumerate(X):
        d=[np.hypot(*((body@np.array([[np.cos(p[2]),np.sin(p[2])],[-np.sin(p[2]),np.cos(p[2])]])+p[:2]-c).T)).min()-.033 for p in P]; k=int(np.argmin(d)); print(nm,'can',i+1,c.round(2),'closest body gap %.1f cm in %s at T=%.1f'%(100*d[k],st[k],L[k]['T']))
