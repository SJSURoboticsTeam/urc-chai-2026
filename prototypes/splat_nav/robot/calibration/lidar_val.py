import os,sys; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paths import *
from lidar_cal import *; from lidar_track import *; import time
n=len(Q); print('--- leave one spot out (calibrated on the other two)')
for k in range(n):
    x,_=solve_cal([i for i in range(n) if i!=k],1,0,T0[:3,3]); np.savez(CAL+'lcal_tmp.npz',P=M.P[M.ok].astype(np.float32),N=M.N[M.ok].astype(np.float32),R=Ro.from_rotvec(x[:3]).as_matrix(),o=x[3:6],bias=x[6]); T=LTrack(CAL+'lcal_tmp.npz'); p,f,e=T.fit(T.base(Q[k],n=4000),PB[k]); print('ABCD'[k],'mount',x[3:6].round(3),'bias %.3f'%x[6],'LiDAR minus camera: %.1f %.1f cm %.1f deg'%(*(100*(p-PB[k])[:2]),np.degrees(wrap(p[2]-PB[k][2]))),'fit %.2f'%f)
x,_=solve_cal(range(n),1,0,T0[:3,3]); np.savez(CAL+'lcal_new.npz',P=M.P[M.ok].astype(np.float32),N=M.N[M.ok].astype(np.float32),R=Ro.from_rotvec(x[:3]).as_matrix(),o=x[3:6],bias=x[6]); T=LTrack(CAL+'lcal_new.npz')
print('--- single scans, start off by 25 cm / 8 deg'); R=np.random.default_rng(0)
for nm,gs,p0 in(('A',a,PB[0]),('B',b,PB[1])):
    E=[]
    for i in R.permutation(len(gs))[:12]:
        th=R.uniform(0,6.28); s0=p0+[.25*np.cos(th),.25*np.sin(th),R.choice([-1,1])*.14]; t1=time.time(); p,f,e=T.fit(T.base(gs[i].astype(float)),s0); E.append([100*np.hypot(*(p-p0)[:2]),abs(np.degrees(wrap(p[2]-p0[2]))),f,time.time()-t1,e])
    E=np.array(E); print(nm,'error cm',E[:,0].round(1),'deg max',E[:,1].max().round(1),'fit min',E[:,2].min().round(2),'cond',E[:,4].min().round(3),'ms',round(1000*np.median(E[:,3])))
print('--- wrong starts (1-2.5 m, any heading): fit of whatever it settles on'); fr=[]
for i in range(30):
    th=R.uniform(0,6.28); d=R.uniform(1,2.5); s0=PB[0]+[d*np.cos(th),d*np.sin(th),R.uniform(-3,3)]; p,f,e=T.fit(T.base(a[i].astype(float)),s0)
    if p is not None and np.hypot(*(p-PB[0])[:2])>.15: fr.append(f)
print('wrong fits p50 %.2f p95 %.2f max %.2f'%(*np.percentile(fr,[50,95]),max(fr)))
print('--- LiDAR alone through test drive 1'); lt=np.array([q['ros'] for q in L]); p=PB[0].copy(); i0=[i for i in range(len(t)) if t[i]>mv[0]-1][0]; last=None; tr=[]
for i in range(i0,len(t)):
    q=L[int(np.abs(lt-t[i]).argmin())]
    if last is not None and q['pose'] and last['pose']: p=p+[0,0,wrap(q['pose'][2]-last['pose'][2])]
    last=q; w=z['P'][o[i]:o[i+1]]; r,f,e=T.fit(T.base(w[:,:3].astype(float)),p); 
    if r is not None and f>.4: p=r
    tr.append((t[i]-t[i0],*p,f)); 
tr=np.array(tr); print(tr[::max(1,len(tr)//14)].round(3)); print('ends %.1f cm %.1f deg from the camera pose at B; lowest fit %.2f'%(100*np.hypot(*(p-PB[1])[:2]),np.degrees(abs(wrap(p[2]-PB[1][2]))),tr[:,4].min()))
