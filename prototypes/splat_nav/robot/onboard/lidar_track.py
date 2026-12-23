"""L2 position tracking on the robot (numpy/scipy only): 3-DoF (x,y,yaw) point-to-plane ICP against the prior map with the measured L2 calibration."""
import numpy as np; from scipy.spatial import cKDTree
wrap=lambda a:(a+np.pi)%(2*np.pi)-np.pi
def correct(P,bias):  r=np.linalg.norm(P,axis=1,keepdims=True); k=(r[:,0]>.35)&(r[:,0]<7); return P[k]*(1+bias/r[k])
class LTrack:
    def __init__(s,f): z=np.load(f); s.P=z['P'].astype(float); s.N=z['N'].astype(float); s.t=cKDTree(s.P); s.R=z['R']; s.o=z['o']; s.bias=float(z['bias'])
    def base(s,raw,w=0.,v=0.,pt=None,n=2500):
        """raw L2 points -> base frame; optional de-skew to the scan stamp with turn rate w and speed v"""
        r=np.linalg.norm(raw,axis=1); k=(r>.35)&(r<7); raw=raw[k]; B=correct(raw,s.bias)@s.R.T+s.o
        if pt is not None and (w or v): a=w*pt[k]; c,q=np.cos(a),np.sin(a); B=np.stack([c*B[:,0]-q*B[:,1]+v*pt[k],q*B[:,0]+c*B[:,1],B[:,2]],1)
        B=B[(B[:,2]>.06)&(B[:,2]<2.2)]; k=np.floor(B/.07).astype(int); _,i=np.unique(k,axis=0,return_index=True); B=B[i]; return B if len(B)<=n else B[np.random.default_rng(0).permutation(len(B))[:n]]
    def fit(s,B,p,ths=(.4,.3,.2,.15,.1,.1,.1)):
        p=np.array(p,float)
        for th in ths:
            c,q=np.cos(p[2]),np.sin(p[2]); W=np.stack([c*B[:,0]-q*B[:,1]+p[0],q*B[:,0]+c*B[:,1]+p[1],B[:,2]],1); d,j=s.t.query(W,distance_upper_bound=th); m=np.isfinite(d)
            if m.sum()<150: return None,0.,None
            N=s.N[j[m]]; r=((W[m]-s.P[j[m]])*N).sum(1); D=W[m,:2]-p[:2]; J=np.stack([N[:,0],N[:,1],N[:,1]*D[:,0]-N[:,0]*D[:,1]],1); w=1/(1+(r/.03)**2); H=J.T@(J*w[:,None]); dx=np.linalg.solve(H+1e-6*np.eye(3),-J.T@(w*r)); p=p+dx; p[2]=wrap(p[2])
        e=np.linalg.eigvalsh(H[:2,:2]); return p,float((d<.06).mean()),float(e[0]/len(B))

def _run(f,qi,qo):
    import signal,queue,multiprocessing as mp; signal.signal(signal.SIGINT,signal.SIG_IGN); T=LTrack(f)
    while True:
        try: m=qi.get(timeout=5)
        except queue.Empty:
            if mp.parent_process() is None or not mp.parent_process().is_alive(): return
            continue
        if m is None: return
        t,raw,p=m
        try: r,fit,_=T.fit(T.base(raw.astype(float)),p,(.25,.2,.15,.1,.1,.1))
        except Exception: r,fit=None,0.
        try: qo.put_nowait((t,r,fit))
        except queue.Full: pass
class Tracker:
    def __init__(s,f): import multiprocessing as mp; c=mp.get_context('fork'); s.qi=c.Queue(1); s.qo=c.Queue(4); s.p=c.Process(target=_run,args=(f,s.qi,s.qo),daemon=True); s.p.start()
    def send(s,*m):
        import queue
        try: s.qi.put_nowait(m)
        except queue.Full: pass
    def poll(s):
        import queue; R=[]
        while True:
            try: R.append(s.qo.get_nowait())
            except queue.Empty: return R
    def close(s): s.p.terminate()
