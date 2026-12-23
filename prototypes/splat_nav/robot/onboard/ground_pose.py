"""Ground-constrained localization: the rover is on the floor, so solve only x, y, yaw from 2D-3D matches + metric depth.
Camera mount (height, pitch, roll) comes from the measured height and a floor-plane fit, not from the URDF."""
import numpy as np; from scipy.optimize import least_squares; from scipy.spatial.transform import Rotation as Ro
CAM_X=.145; CAM_Y=.052   # measured from the turn pivot (URDF says .0288, 0: the camera has been moved)
def fit_mount(z,K,h=.105):
    """floor plane in the camera frame from the near rows -> (height, pitch down, roll) in m, rad."""
    v,u=np.mgrid[330:478:3,4:640:3]; d=z[v,u]; X=np.stack([(u-K[0,2])/K[0,0]*d,(v-K[1,2])/K[1,1]*d,d],-1); k=(d>.2)&(d<1.2)&(abs(X[...,1]-h)<.04); P=X[k]
    for _ in range(8): a=np.linalg.lstsq(np.c_[P[:,0],P[:,2],np.ones(len(P))],P[:,1],rcond=None)[0]; r=P@[-a[0],1,-a[1]]-a[2]; P=P[abs(r)<max(.006,2*np.median(abs(r)))]
    n=np.array([-a[0],1,-a[1]]); s=np.linalg.norm(n); n/=s; return a[2]/s,float(np.arcsin(-n[2])*-1),float(np.arcsin(n[0])),len(P)
def mount(h,pitch=0.,roll=0.):
    """base<-camera optical; base on floor, x fwd, y left, z up. pitch>0 looks down."""
    T=np.eye(4); R=np.array([[0,0,1],[-1,0,0],[0,-1,0.]]); T[:3,:3]=Ro.from_euler('y',pitch).as_matrix()@Ro.from_euler('x',roll).as_matrix()@R; T[:3,3]=[CAM_X,CAM_Y,h]; return T
def solve(uv,X,zd,K,Tbc,p0,px=1.5,iters=2):
    """uv Nx2, X Nx3 ground-frame landmarks (z up, floor=0), zd depth or nan. -> pose, cov, inlier mask, reproj median px, depth residual median m"""
    has=np.isfinite(zd); zz=np.where(has,zd,1.); sz=.02+.025*zz**2          # D435 error grows with range^2
    def res(p,full=False):
        c,s=np.cos(p[2]),np.sin(p[2]); R=np.array([[c,-s,0],[s,c,0],[0,0,1]]); q=((X-[p[0],p[1],0])@R-Tbc[:3,3])@Tbc[:3,:3]; w=np.maximum(q[:,2],.05); e=q[:,:2]/w[:,None]*[K[0,0],K[1,1]]+[K[0,2],K[1,2]]-uv; dz=np.where(has,q[:,2]-zz,0)
        return (e,dz) if full else np.r_[(e/px).ravel(),dz/sz]
    best=None
    for dyaw in(0,):
        s=least_squares(res,p0,loss='cauchy',f_scale=2.,x_scale=[1,1,.3]); best=s
    e,dz=res(best.x,True); n=np.linalg.norm(e,axis=1); ok=n<8; return best.x,np.linalg.pinv(best.jac.T@best.jac),ok,float(np.median(n[ok])) if ok.any() else 99.,float(np.median(abs(dz[has&ok]))) if (has&ok).any() else np.nan,float(np.median(dz[has&ok])) if (has&ok).any() else np.nan

def solve_lean(uv,X,K,Tbc,p0,px=1.5,sig=np.radians(1.)):
    """x,y,yaw plus a small body lean (pitch, roll; prior sigma 1 deg) because real floors are uneven: 1 deg is ~10 px. -> pose, cov, inliers, median px, lean"""
    Rb,tb=Tbc[:3,:3],Tbc[:3,3]
    def proj(p):
        L=Ro.from_euler('yx',p[3:5]).as_matrix(); c,s=np.cos(p[2]),np.sin(p[2]); Y=(X-[p[0],p[1],0])@np.array([[c,-s,0],[s,c,0],[0,0,1]]); C=(Y@L-tb)@Rb; return C[:,:2]/np.maximum(C[:,2:],.05)*K[[0,1],[0,1]]+K[:2,2]
    p=np.r_[p0,0,0].astype(float)
    for gate in(40,20,12,8):
        e=np.hypot(*(proj(p)-uv).T); m=e<gate
        if m.sum()<8: break
        def F(q): return np.r_[((proj(q)-uv)[m]/px).ravel(),q[3:5]/sig]
        r=least_squares(F,p,loss='cauchy',max_nfev=20); p=r.x
    e=np.hypot(*(proj(p)-uv).T); ok=e<8
    J=r.jac if m.sum()>=8 else np.eye(5); cov=np.linalg.inv(J.T@J+1e-9*np.eye(5))[:3,:3]; p[2]=(p[2]+np.pi)%(2*np.pi)-np.pi
    return p[:3],cov,ok,float(np.median(e[ok])) if ok.any() else 99.,p[3:5]
