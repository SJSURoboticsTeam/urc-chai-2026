"""End-to-end test without ROS: real low-height images + simulated L2 + closed-loop base. Tests the plumbing, not accuracy (map contains these frames)."""
import os,sys; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paths import *
from core import *; from localize import *; from verify import Verifier; from eval_change import view; from lidar_loc import simulate_l2
t0=time.time(); m=Map.load(f'{ROOT}/atlas/living_room.npz'); fy=float(np.load(f'{ROOT}/atlas/living_room.npz')['floor_y']); print('bundle loaded',round(time.time()-t0,1),'s',len(m.kf),'kf'); C=m.cloud.astype(float); lm=LidarMap(C); loc=Localizer(m); ver=Verifier(C); T=np.load(f'{ROOT}/work/T_map_{DAY}.npy'); rng=np.random.default_rng(0)
fl=json.load(open(f'{ROOT}/data/{DAY}/metadata.json'))['floorY']; F=[f for f in refined(DAY)[0] if f['obs']>=60 and f['c2w'][1,3]-fl<.6 and upright_k(f['c2w'])==0]; Tbl=np.eye(4); Tbl[:3,:3]=np.array([[0,0,1],[1,0,0],[0,1,0]]); Tbl[:3,3]=[.12,0,.15]
def rig(f):
    g=T@f['c2w']; z=G_M[:3,:3]@g[:3,2]; p=np.array([g[0,3],-g[2,3],np.arctan2(z[1],z[0])]); return p,np.linalg.inv(base_to_map(p,ground=fy))@g
for n,f in enumerate(F[:6]):
    p,Tbc=rig(f); c=Core(loc,lm,Tbc,Tbl,fy,dict(learn=False),ver); im,K,d=view(DAY,f); t=0.; a=[]
    for k in range(3): t+=.5; a.append(c.on_image(t,im,K,d)); c.f.odom(t+.01,np.zeros(3))
    if c.f.x is None: print(f['index'],a,c.info,'-> stays stopped:',c.command(t)[3]); continue
    e0=np.hypot(*(c.f.x-p)[:2])*100; scan=lambda q:simulate_l2(C,base_to_map(q,ground=fy)@Tbl,rng=rng,n=6000)
    x=p.copy(); goal=comp(p,[-.5,.3,.4]); c.goal=goal; v=np.zeros(3); st=[]; ic=[]; 
    for k in range(400):
        t+=.05; dx=v*.05; x=comp(x,dx); c.on_odom(t,dx*[1.03,.95,1.02]); c.last_abs=t
        if k%4==0: ic.append(c.on_scan(t,scan(x)))
        *v,s=c.command(t); v=np.array(v); st.append(s)
        if s=='DONE': break
    print(f['index'],a[-1],f'fix err {e0:.1f}cm | icp',{q:ic.count(q) for q in set(ic)},'| end',s,f'after {k*.05:.1f}s, true goal err {np.hypot(*(x-goal)[:2])*100:.1f}cm {np.degrees(abs(wrap(x[2]-goal[2]))):.1f}deg, states',sorted(set(st)))
# safety: wall-in-front must stop, stale VPS must stop, wrong floor height must be refused
c.goal=comp(c.f.x,[1,0,0]); y,z=np.meshgrid(np.linspace(-.3,.3,30),np.linspace(.05,.35,15)); B=np.c_[np.full(y.size,.35),y.ravel(),z.ravel()]; c.last_abs=t; c.obst=(t,B[:,:2]); print('obstacle ->',c.command(t)); c.obst=(t,np.zeros((0,2))); print('stale ->',c.command(t+20)); c.fy+=.5; print('wrong height ->',c.on_image(t,im,K,d))
