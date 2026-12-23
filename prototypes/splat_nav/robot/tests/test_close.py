import os,sys; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paths import *
import vps_client as v; from core import *; from localize import *; from scipy.spatial import cKDTree
def run(m,g,pr,tag): v.m=m; p,s,_=v.fix(g['im'],g['z'],g['K'],pr); print(tag,None if p is None else p.round(3),s); return p
A=v.m; B=Map.load(f'{ROOT}/atlas/bedroom.npz'); F=[np.load(S+f) for f in('grab.npz','grab2.npz','grab3.npz','grab4.npz')]
for i,g in enumerate(F):
    ps=[run(A,g,None,f'frame{i} cold')]; q=ps[0] if ps[0] is not None else np.array([-1.334,-.885,3.19])
    for d in([.2,0,.1],[-.2,.2,-.15]): ps.append(run(A,g,q+d,f'frame{i} prior off by {d}'))
    ok=[p for p in ps if p is not None]; print('   spread cm',(100*np.ptp(np.array(ok)[:,:2],0)).round(1) if ok else None)
fa=n=0; fy=v.fy; tree=v.tree
v.fy=float(np.load(f'{ROOT}/atlas/bedroom.npz')['floor_y']); v.tree=cKDTree(B.cloud.astype(float)@G_M[:3,:3].T-[0,0,v.fy])
for i,g in enumerate(F): n+=1; fa+=run(B,g,None,f'frame{i} WRONG ROOM') is not None
v.fy=fy; v.tree=tree; TR={0:[-1.21,-.717],1:[-1.24,-.70],2:[-1.24,-.70],3:[-1.334,-.885]}; R=np.random.default_rng(0)
for i,g in enumerate(F):      # living-room map, but only keyframes from elsewhere may be used: must be right or refuse
    al=A.kf; bk=A.bank; Fr=A.F
    for k in range(5):
        ii=R.permutation(len(al))[:25]; A.kf=[al[j] for j in ii]; A.bank=bk[torch.as_tensor(ii.copy(),device=bk.device)]; A.F=[Fr[j] for j in ii]; p=run(A,g,None,f'frame{i} 25 random keyframes'); n+=1
        if p is not None and np.hypot(*(p[:2]-TR[i]))>.3: fa+=1; print('   ^^^ WRONG')
    A.kf=al; A.bank=bk; A.F=Fr
print('wrong poses accepted',fa,'/',n)
