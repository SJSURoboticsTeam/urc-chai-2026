import os,sys; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paths import *
from lidar_cal import *; from lidar_track import *
T=LTrack(CAL+'lcal.npz'); lt=np.array([q['ros'] for q in L]); W=np.array([q['cmd'] for q in L]); p=PB[0].copy(); last=None; tr=[]
for i in range(len(t)):
    q=L[int(np.abs(lt-t[i]).argmin())]
    if last is not None and q['pose'] and last['pose']: p=p+[0,0,wrap(q['pose'][2]-last['pose'][2])]
    last=q; r,f,e=T.fit(T.base(z['P'][o[i]:o[i+1],:3].astype(float)),p)
    if r is not None and f>.4: p=r
    tr.append((t[i],*p,f))
tr=np.array(tr); th=np.unwrap(tr[:,3]); g=(tr[:,4]>.5)&(tr[:,0]>mv[0]-1)&(tr[:,0]<mv[0]+9.2)      # turning-only part (no forward command yet)
c,s=np.cos(th[g]),np.sin(th[g]); n=g.sum(); A=np.zeros((2*n,4)); A[:n,0]=1; A[n:,1]=1; A[:n,2]=c; A[:n,3]=-s; A[n:,2]=s; A[n:,3]=c; y=np.r_[tr[g,1],tr[g,2]]; x,*_=np.linalg.lstsq(A,y,rcond=None); r=y-A@x
print('base = pivot + R*[%.3f, %.3f]  (base frame origin sits this far fwd/left of the pivot); turn range %.0f deg, n %d, rms %.1f cm vs %.1f cm if assumed fixed'%(x[2],x[3],np.degrees(np.ptp(th[g])),n,100*np.sqrt((r**2).mean()*2),100*np.hypot(np.std(tr[g,1]),np.std(tr[g,2]))))
print('from A->B,C camera poses only:'); X=[];Y=[]
print('camera in assumed base:',v.Tbc[:3,3].round(3),' => camera is %.3f m ahead of the pivot'%(v.Tbc[0,3]+x[2]))
