"""ROS-free robot core: VPS (D435) + scan-to-map ICP (L2) + odometry -> pose -> mecanum velocity command."""
import os,sys; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paths import *
import os,sys; sys.path.insert(0,os.path.join(os.path.dirname(os.path.abspath(__file__)),'..','src'))
import numpy as np, threading
from nav import Fusion,Servo,to_se2,G_M,comp,wrap
from lidar_loc import LidarMap
def base_to_map(p,h=0.,ground=0.):
    """SE2 ground pose -> map<-base 4x4 (map is y-up)."""
    c,s=np.cos(p[2]),np.sin(p[2]); T=np.eye(4); T[:2,:2]=[[c,-s],[s,c]]; T[:3,3]=[p[0],p[1],ground]; return np.linalg.inv(G_M)@T
class Core:
    def __init__(s,loc,lidar_map,T_base_cam,T_base_lidar,floor_y,cfg=None,verifier=None):
        """T_base_cam: base<-camera optical; T_base_lidar: base<-L2. floor_y: map y of the floor (base origin is on the floor)."""
        s.c=dict(min_inl=40,min_ratio=.25,max_tilt=np.radians(8),max_h=.12,stop_dist=.30,half_width=.16,z_lo=.04,z_hi=.40,fix_timeout=8.,min_geo=.5,add_geo=.5,learn=True); s.c.update(cfg or {})
        s.loc,s.lm,s.Tbc,s.Tbl,s.fy=loc,lidar_map,T_base_cam,T_base_lidar,floor_y; s.f=Fusion(); s.servo=Servo(); s.goal=None; s.obst=None; s.last_abs=-1e9; s.lock=threading.RLock(); s.info={}; s.ver=verifier; s.pend=[]
    def on_odom(s,t,d):
        with s.lock: s.f.odom(t,d)
    def on_image(s,t,rgb,K,depth):
        """Slow (~0.3-1 s): call from its own thread. t = image stamp, not now()."""
        with s.lock: prior=None if s.f.x is None else base_to_map(s.f.x,ground=s.fy)@s.Tbc
        r=s.loc(rgb,K,depth,prior=prior); s.info['vps']=dict(n=r['n'],ratio=r.get('ratio',0)); 
        if not r['ok'] or r['n']<s.c['min_inl'] or r['ratio']<s.c['min_ratio']: return 'weak'
        Tb=r['T']@np.linalg.inv(s.Tbc); up=(G_M@Tb)[:3,2]
        # physical check: a floor robot must come out upright and at floor height, which kills most gross PnP errors
        if np.arccos(np.clip(up[2],-1,1))>s.c['max_tilt'] or abs(Tb[1,3]-s.fy)>s.c['max_h']: return 'off-floor'
        geo=s.ver.score(r['T'],K,depth,rgb.shape[1]) if s.ver is not None and depth is not None else np.nan; s.info['vps']['geo']=geo
        if geo<s.c['min_geo']: return 'geometry'
        with s.lock:
            ok=s.f.update(t,to_se2(Tb),(.05,.05,np.radians(1.5)),True)
            if ok: s.last_abs=t
        if ok and s.c['learn'] and depth is not None: s._learn(r,K,depth,rgb.shape[1],geo)
        return 'accepted' if ok else 'gated'
    def _learn(s,r,K,depth,W,geo):
        """Long-term change: decay vanished landmarks; add a view where the map explains the image poorly. Only from triple-checked poses."""
        if not(geo>s.c['add_geo'] and r['n']>=60 and s.f.P[0,0]**.5<.05): return
        m=s.loc.m; m.observe(r['T'],K,depth,W); C=r['T'][:3,3]; Z=r['T'][:3,2]
        near=[f for f in m.F if np.linalg.norm(f['c2w'][:3,3]-C)<.4 and f['c2w'][:3,2]@Z>.94]; stale=r['n']<250
        if (not near or stale) and len(near)<4: m.add_keyframe(r['q'],r['T'],K,depth,W); s.info['added']=s.info.get('added',0)+1
    def on_scan(s,t,P):
        """P: Nx3 L2 points in the lidar frame, ~0.2 s accumulated and de-skewed."""
        P=P[np.isfinite(P).all(1)]; r=np.linalg.norm(P,axis=1); P=P[(r>.15)&(r<10)]; B=P@s.Tbl[:3,:3].T+s.Tbl[:3,3]
        body=(abs(B[:,0])<.2)&(abs(B[:,1])<.16); s.obst=(t,B[(B[:,2]>s.c['z_lo'])&(B[:,2]<s.c['z_hi'])&~body][:,:2])
        with s.lock:
            if s.f.x is None: return 'no-prior'
            x=s.f.x.copy(); f=s.f
        T,fr,rms,H=s.lm.icp(P,base_to_map(x,ground=s.fy)@s.Tbl,iters=(.4,.4,.3,.3,.2,.15,.1,.1))
        if fr<.55 or rms>.05: return 'poor'
        Tb=T@np.linalg.inv(s.Tbl); w=np.linalg.eigvalsh(H[3:,3:][np.ix_([0,2],[0,2])])[0]
        if w<2e4: return 'degenerate'                                   # e.g. a single wall: position along it is unobservable
        with s.lock: return 'accepted' if f is s.f and s.f.update(t,to_se2(Tb),(.03,.03,np.radians(1))) else 'gated'
    def command(s,t):
        """-> vx,vy,wz (base frame), state. Zero whenever lost, stale, or blocked."""
        with s.lock:
            if s.goal is None: return 0.,0.,0.,'IDLE'
            if s.f.x is None: return 0.,0.,0.,'NO_POSE'
            if t-s.last_abs>s.c['fix_timeout']: return 0.,0.,0.,'VPS_STALE'
            vx,vy,w,st=s.servo(s.f.x,s.f.P,s.goal)
        if s.obst is None or t-s.obst[0]>.6: return 0.,0.,0.,'NO_LIDAR'
        v=np.hypot(vx,vy)
        if v>1e-3 and len(s.obst[1]):
            u=np.array([vx,vy])/v; a=s.obst[1]@u; b=abs(s.obst[1]@[-u[1],u[0]])
            if ((a>0)&(a<s.c['stop_dist']+.15)&(b<s.c['half_width'])).sum()>=4: return 0.,0.,0.,'BLOCKED'
        return vx,vy,w,st
