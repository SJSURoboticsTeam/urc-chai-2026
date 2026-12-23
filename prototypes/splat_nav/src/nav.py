"""Planar pose fusion (odometry + L2 ICP + delayed VPS fixes) and pose-based servoing for a differential-drive or holonomic base.
Ground frame: X=map x, Y=-map z, yaw about map +y (right-handed, z up) - matches ROS REP-103."""
import numpy as np
from collections import deque
wrap=lambda a:(a+np.pi)%(2*np.pi)-np.pi
G_M=np.array([[1,0,0,0],[0,0,-1,0],[0,1,0,0],[0,0,0,1.]])        # ground<-map (y-up -> z-up)
def to_se2(T_map_base):                                            # base: x fwd, y left, z up
    T=G_M@T_map_base; return np.array([T[0,3],T[1,3],np.arctan2(T[1,0],T[0,0])])
def comp(p,d): c,s=np.cos(p[2]),np.sin(p[2]); return np.array([p[0]+c*d[0]-s*d[1],p[1]+s*d[0]+c*d[1],wrap(p[2]+d[2])])
class Fusion:
    """EKF with measurement-time replay, so a VPS fix computed 0.5 s ago is applied where the robot WAS, not where it is."""
    CHI=16.3   # 99.9% for 3 dof
    def __init__(s,slip=(0.,0.,0.)): s.x=None; s.h=deque(maxlen=400); s.rej=[]; s.slip=slip     # random-walk std: m per sqrt(rad) turned, m per sqrt(m), rad per sqrt(rad)
    def init(s,t,p,P=np.diag([.1,.1,.1])**2): s.x,s.P=np.array(p,float),P.copy(); s.h.clear(); s.h.append([t,s.x.copy(),s.P.copy(),np.zeros(3)]); s.rej=[]
    @staticmethod
    def _agree(a): return len(a)==3 and max(np.hypot(*(u-v)[:2]) for u in a for v in a)<.3 and max(abs(wrap(u[2]-v[2])) for u in a for v in a)<.2
    def _pred(s,x,P,d):
        c,n=np.cos(x[2]),np.sin(x[2]); F=np.eye(3); F[0,2]=-n*d[0]-c*d[1]; F[1,2]=c*d[0]-n*d[1]; l=np.hypot(*d[:2]); R=np.array([[c,-n,0],[n,c,0],[0,0,1]])
        return comp(x,d),F@P@F.T+R@np.diag([(.05*l+2e-4)**2,(.05*l+2e-4)**2,(.05*abs(d[2])+.02*l+2e-4)**2])@R.T+np.diag([s.slip[0]**2*abs(d[2])+s.slip[1]**2*l]*2+[s.slip[2]**2*abs(d[2])])
    def _since(s,t0):      # composed odometry after time t0
        d=np.zeros(3)
        for h in s.h:
            if h[0]>t0+1e-6: d=comp(d,h[3])
        return d
    def odom(s,t,d):
        if s.x is None: return
        s.x,s.P=s._pred(s.x,s.P,d); s.h.append([t,s.x.copy(),s.P.copy(),np.array(d,float)])
    def update(s,t,z,sig,absolute=False):
        """z=[x,y,yaw] measured at time t. absolute=True for VPS: repeated mutually consistent rejections re-initialise the filter."""
        sig=np.asarray(sig,float)
        if s.x is None:
            if absolute:       # never trust a single global fix: need 3 mutually consistent ones, robot stationary
                s.boot=[*getattr(s,'boot',[]),np.array(z,float)][-3:]
                if s._agree(s.boot): s.init(t,np.r_[np.median([b[:2] for b in s.boot],0),s.boot[-1][2]],np.diag(sig**2)); s.boot=[]; return True
            return False
        i=max((k for k in range(len(s.h)) if s.h[k][0]<=t+1e-6),default=None)
        if i is None: return False
        x,P=s.h[i][1],s.h[i][2]; y=np.array(z)-x; y[2]=wrap(y[2]); S=P+np.diag(sig**2)
        if y@np.linalg.solve(S,y)>s.CHI:
            if absolute:
                d=np.array(z,float)
                for k in range(i+1,len(s.h)): d=comp(d,s.h[k][3])      # carry the fix to now
                s.rej=[comp(p,s._since(tp)) for p,tp in s.rej[-2:]]+[d]; ok=s._agree(s.rej); s.rej=[(p,s.h[-1][0]) for p in s.rej]
                if ok: s.init(s.h[-1][0],d,np.diag((2*sig)**2)); return True
            return False
        s.rej=[]; K=P@np.linalg.inv(S); s.h[i][1]=x+K@y; s.h[i][1][2]=wrap(s.h[i][1][2]); s.h[i][2]=(np.eye(3)-K)@P
        for k in range(i+1,len(s.h)): s.h[k][1],s.h[k][2]=s._pred(s.h[k-1][1],s.h[k-1][2],s.h[k][3])
        s.x,s.P=s.h[-1][1].copy(),s.h[-1][2].copy(); return True
class Servo:
    """Returns vx,vy,wz,state. Far: drive toward the goal along a line-of-sight law. Near: align heading. Slows with distance AND with pose uncertainty; stops if lost."""
    def __init__(s,holonomic=True,vmax=.3,wmax=.8,tol=.03,atol=np.radians(2),sig_stop=.25): s.__dict__.update(holonomic=holonomic,vmax=vmax,wmax=wmax,tol=tol,atol=atol,sig_stop=sig_stop,final=False)
    def __call__(s,x,P,goal):
        sg=np.sqrt(max(P[0,0],P[1,1]))
        if sg>s.sig_stop: return 0.,0.,0.,'LOST'
        d=goal[:2]-x[:2]; r=np.hypot(*d)
        if s.holonomic:         # mecanum: translate and rotate together, all axes closed-loop until both errors are inside tolerance
            e=wrap(goal[2]-x[2])
            if r<s.tol and abs(e)<s.atol: return 0.,0.,0.,'DONE'
            c,n=np.cos(x[2]),np.sin(x[2]); sp=min(s.vmax,.8*r)*np.clip(1.5-sg/s.sig_stop,.2,1)/max(r,1e-6); return float(sp*(c*d[0]+n*d[1])),float(sp*(-n*d[0]+c*d[1])),float(np.clip(1.2*e,-s.wmax,s.wmax)),'DRIVE'
        s.final=r<(s.tol*2 if s.final else s.tol)
        if s.final:
            e=wrap(goal[2]-x[2]); return (0.,0.,0.,'DONE') if abs(e)<s.atol else (0.,0.,float(np.clip(1.5*e,-s.wmax,s.wmax)),'ALIGN')
        b=wrap(np.arctan2(d[1],d[0])-x[2]); back=abs(b)>np.pi/2 and r<.3; b=wrap(b+np.pi) if back else b; v=min(s.vmax,.8*r)*max(np.cos(b),0)**3*np.clip(1.5-sg/s.sig_stop,.2,1); return float(-v if back else v),0.,float(np.clip(1.8*b,-s.wmax,s.wmax)),'DRIVE'
def simulate(vps_err,icp_sig=(.02,np.radians(.5)),n=200,vps_dt=1.,lat=.5,use_icp=True,seed=0,T=60):
    """vps_err: Nx3 empirical [trans err m, yaw err rad, accepted 0/1]; bootstrap-sampled. Odometry has 3% scale + 2% heading-bias error."""
    rng=np.random.default_rng(seed); out=[]
    for _ in range(n):
        x=np.array([0,0,rng.uniform(-np.pi,np.pi)]); goal=np.array([*(rng.uniform(1.5,3)*np.array([np.cos(a:=rng.uniform(0,2*np.pi)),np.sin(a)])),rng.uniform(-np.pi,np.pi)]); f=Fusion(); c=Servo(); dt=.05; q=[]; sc=1+rng.normal(0,.03); wb=rng.normal(0,.02); nxt=0; mx=0; st=''; v=vy=w=0; done=0
        for k in range(int(T/dt)):
            t=k*dt; d=np.array([v*dt,vy*dt,w*dt]); x=comp(x,d); f.odom(t,d*[sc,sc*.95,1]+[0,0,wb*abs(v)*dt]+rng.normal(0,[3e-4,1e-4,3e-4]))
            if t>=nxt:
                nxt=t+vps_dt; e=vps_err[rng.integers(len(vps_err))]
                if e[2]: a=rng.uniform(0,2*np.pi); q.append((t+lat,t,x+[e[0]*np.cos(a),e[0]*np.sin(a),e[1]*rng.choice([-1,1])]))
            while q and q[0][0]<=t: _,tm,z=q.pop(0); f.update(tm,z,(.05,.05,np.radians(1.5)),True)
            if use_icp and k%2==0 and f.x is not None: f.update(t,x+rng.normal(0,[icp_sig[0]]*2+[icp_sig[1]]),(.03,.03,np.radians(1)))
            if f.x is None: continue
            v,vy,w,st=c(f.x,f.P,goal); mx=max(mx,np.hypot(*(f.x-x)[:2])); done=done+1 if st=='DONE' else 0
            if done>10: break
        out.append((np.hypot(*(x-goal)[:2]),abs(wrap(x[2]-goal[2])),done>10,t,mx))
    o=np.array(out,float); return dict(reached=o[:,2].mean(),goal_cm_med=np.median(o[:,0])*100,goal_cm_p95=np.percentile(o[:,0],95)*100,yaw_deg_p95=np.degrees(np.percentile(o[:,1],95)),time_s=np.median(o[:,3]),worst_est_err_cm=np.percentile(o[:,4],95)*100)
