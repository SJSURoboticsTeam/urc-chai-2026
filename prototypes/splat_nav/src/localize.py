"""6-DoF localization of an RGB(-D) frame in a refined scan map. Map frame = ARKit-style metric world, +Y up. Poses are OpenCV c2w.
   Stage 1: ALIKED retrieval -> LightGlue vs top-K keyframes -> PnP (MAGSAC) -> robust reprojection+depth refinement
   Stage 2: render splat RGB-D at the estimate, match query<->render, re-solve with the added correspondences."""
import os; os.environ.setdefault('PYTORCH_ENABLE_MPS_FALLBACK','1'); os.environ.setdefault('PYTORCH_MPS_LOW_WATERMARK_RATIO','0.5')
import torch,time; from common import *; from dataset import refined; from scipy.optimize import least_squares; from scipy.spatial.transform import Rotation as Ro
from lightglue import ALIKED,LightGlue
DEV='cuda' if torch.cuda.is_available() else 'mps' if torch.backends.mps.is_available() else 'cpu'; HALF=DEV!='cpu'
def sync(): 
    if DEV=='mps': torch.mps.synchronize()
class Net:
    def __init__(s,nkp=2048):
        s.ex=ALIKED(max_num_keypoints=nkp,detection_threshold=.005).eval().to(DEV); s.lg=LightGlue(features='aliked',depth_confidence=-1,width_confidence=-1).eval().to(DEV)
        if HALF: s.lg=s.lg.half()
        s.ty=torch.float16 if HALF else torch.float32
    @torch.no_grad()
    def extract(s,rgb,k=0):
        r=np.ascontiguousarray(np.rot90(rgb,k)); q=s.ex({'image':torch.from_numpy(r).permute(2,0,1)[None].float().to(DEV)/255}); kr=q['keypoints'][0]
        return dict(kr=kr,desc=q['descriptors'][0],size=torch.tensor([r.shape[1],r.shape[0]],device=DEV),kp=rot_pts_back(kr.cpu().numpy()+.5,k,rgb.shape[1],rgb.shape[0]))
    @torch.no_grad()
    def match(s,A,B,th=.2):
        f=lambda Q:dict(keypoints=Q['kr'][None].to(s.ty),descriptors=Q['desc'][None].to(s.ty),image_size=Q['size'][None].to(s.ty))
        r=s.lg({'image0':f(A),'image1':f(B)}); m=r['matches0'][0].cpu().numpy(); c=r['matching_scores0'][0].float().cpu().numpy(); i=np.where((m>-1)&(c>th))[0]; return i,m[i]
class Map:
    def __init__(s,scans,splat=None,nret=1024,exclude=()):
        """scans: name or [(name, map<-scan 4x4), ...]; exclude: {(name,index)} left out (evaluation)."""
        scans=[(scans,np.eye(4))] if isinstance(scans,str) else scans; s.F=[]; s.kf=[]; rng=np.random.default_rng(0); Z={}
        for n,T in scans:
            F,Z[n]=refined(n); s.F+=[dict(f,T_ms=T) for f in F if f['obs']>=30 and (n,f['index']) not in exclude]
        for f in s.F:
            scan=f['scan']; z=Z[scan]; T=f['T_ms']; a=np.load(f"{ROOT}/work/feat/{scan}_{f['index']:06d}.npz"); kp=a['kp']; X=lift(f,kp); n=cv2.undistortPoints(kp[:,None].astype(float),f['K'],f['dist'])[:,0]
            W=np.c_[n*X[:,2:],X[:,2]]@f['c2w'][:3,:3].T+f['c2w'][:3,3]; m=z['cam']==f['index']; W[z['kpi'][m]]=z['X'][z['pt'][m]]   # BA landmarks override raw LiDAR lifts
            W=W@T[:3,:3].T+T[:3,3]; f['c2w']=T@f['c2w']
            s.kf.append(dict(kr=torch.from_numpy(a['kr']).float().to(DEV),desc=torch.from_numpy(a['desc']).float().to(DEV),size=torch.tensor(a['size'],device=DEV),X=W))
        s.bank=torch.stack([k['desc'][torch.from_numpy(rng.choice(len(k['desc']),nret,replace=len(k['desc'])<nret)).to(DEV)] for k in s.kf]); s.G=None
        if splat:
            from render import load_ply; s.G=load_ply(splat)
    def persistence(s,j):
        k=s.kf[j]; return k.setdefault('p',np.full(len(k['X']),.7))
    def observe(s,T,K,depth,W,kfs=None):
        """Free-space evidence from a trusted pose: landmarks we now see THROUGH decay, confirmed ones recover."""
        k=depth.shape[1]/W; h,w=depth.shape
        for j in (range(len(s.kf)) if kfs is None else kfs):
            X=s.kf[j]['X']; p=s.persistence(j); q=(X-T[:3,3])@T[:3,:3]; z=q[:,2]
            with np.errstate(all='ignore'): u=(q[:,0]/z*K[0,0]+K[0,2])*k; v=(q[:,1]/z*K[1,1]+K[1,2])*k; m=np.isfinite(z)&(z>.3)&(z<3.5)&(u>2)&(v>2)&(u<w-3)&(v<h-3)
            i=np.where(m)[0]; a,b=u[i].astype(int),v[i].astype(int); N=np.stack([depth[b+y,a+x] for y in(-2,0,2) for x in(-2,0,2)]); ok=(N>.15).all(0); lo,hi=N.min(0),N.max(0); t=.10+.03*z[i]
            gone=ok&(lo>z[i]+t); seen=ok&(lo<z[i]+.05)&(hi>z[i]-.05); p[i[gone]]*=.6; p[i[seen]]+=.4*(1-p[i[seen]])
    def add_keyframe(s,q,T,K,depth,W,nret=1024):
        z=zat(depth,q['kp'],depth.shape[1]/W); X=np.stack([(q['kp'][:,0]-K[0,2])/K[0,0]*z,(q['kp'][:,1]-K[1,2])/K[1,1]*z,z],1)@T[:3,:3].T+T[:3,3]
        if np.isfinite(z).sum()<100: return False
        s.kf.append(dict(kr=q['kr'],desc=q['desc'],size=q['size'],X=X,p=np.full(len(X),.7),added=True)); s.F.append(dict(c2w=T)); i=torch.randint(len(X),(nret,),device=DEV) if len(X)<nret else torch.randperm(len(X),device=DEV)[:nret]; s.bank=torch.cat([s.bank,q['desc'][i][None]]); return True
    def save(s,path,cloud=None,**extra):
        d=dict(c2w=np.array([f['c2w'] for f in s.F]),n=np.array([len(k['kr']) for k in s.kf]),size=np.array([k['size'].cpu().numpy() for k in s.kf]),kr=np.concatenate([k['kr'].cpu().numpy() for k in s.kf]).astype(np.float32),desc=np.concatenate([k['desc'].cpu().numpy() for k in s.kf]).astype(np.float16),X=np.concatenate([k['X'] for k in s.kf]).astype(np.float32),bank=s.bank.cpu().numpy().astype(np.float16))
        d.update(extra,p=np.concatenate([s.persistence(j) for j in range(len(s.kf))]).astype(np.float32))
        if cloud is not None: d['cloud']=cloud.astype(np.float32)
        np.savez_compressed(path,**d)
    @classmethod
    def load(c,path,splat=None):
        """Robot-side: needs only the bundle, not the scans."""
        z=np.load(path); s=c.__new__(c); s.F=[dict(c2w=T) for T in z['c2w']]; o=np.r_[0,np.cumsum(z['n'])]; kr,ds,X=z['kr'],z['desc'].astype(np.float32),z['X'].astype(float); T=lambda a:torch.from_numpy(a).to(DEV)
        s.kf=[dict(kr=T(kr[a:b]),desc=T(ds[a:b]),size=T(z['size'][i]),X=X[a:b],p=z['p'][a:b].astype(float)) for i,(a,b) in enumerate(zip(o[:-1],o[1:]))]; s.bank=T(z['bank'].astype(np.float32)); s.cloud=z['cloud'] if 'cloud' in z.files else None; s.G=None
        if splat:
            from render import load_ply; s.G=load_ply(splat)
        return s
    @torch.no_grad()
    def retrieve(s,q,k,near=None):
        d=q['desc'][:1024]; sim=torch.einsum('nd,bmd->bnm',d,s.bank); v,j=sim.max(2); w=sim.max(1).indices; ok=(w.gather(1,j)==torch.arange(len(d),device=DEV)[None])&(v>.7); c=ok.sum(1).float().cpu().numpy()
        if near is not None:   # tracking: favour keyframes near the predicted pose
            C=np.array([f['c2w'][:3,3] for f in s.F]); Z=np.array([f['c2w'][:3,2] for f in s.F]); c=c+30*np.exp(-np.linalg.norm(C-near[:3,3],axis=1))*np.maximum(Z@near[:3,2],0)
        return np.argsort(-c)[:k]
def refine(T,K,uv,X,z=None,px=1.5):
    """robust min of reprojection + metric depth; returns c2w, covariance (6x6; rotvec, translation in camera axes)."""
    R0,C0=T[:3,:3],T[:3,3]; has=np.isfinite(z) if z is not None else np.zeros(len(X),bool); zz=np.where(has,z,1.) if z is not None else np.ones(len(X)); sz=.01+.01*zz**2
    def r(p):
        R=R0@Ro.from_rotvec(p[:3]).as_matrix(); q=(X-C0-R0@p[3:])@R; w=np.maximum(q[:,2],.05); e=(q[:,:2]/w[:,None]*K[0,0]+[K[0,2],K[1,2]]-uv)/px; return np.r_[e.ravel(),np.where(has,(q[:,2]-zz)/sz,0)]
    s=least_squares(r,np.zeros(6),loss='cauchy',f_scale=1.5,x_scale='jac',max_nfev=25); O=np.eye(4); O[:3,:3]=R0@Ro.from_rotvec(s.x[:3]).as_matrix(); O[:3,3]=C0+R0@s.x[3:]
    return O,np.linalg.pinv(s.jac.T@s.jac)
def pnp(K,uv,X,th,seed=0):
    if len(X)<8: return None
    pr=cv2.UsacParams(); pr.threshold=th; pr.confidence=.9999; pr.maxIterations=5000; pr.sampler=cv2.SAMPLING_UNIFORM; pr.score=cv2.SCORE_METHOD_MAGSAC; pr.loMethod=cv2.LOCAL_OPTIM_SIGMA; pr.loIterations=10; pr.loSampleSize=20; pr.randomGeneratorState=seed
    try: ok,_,rv,t,inl=cv2.solvePnPRansac(X.astype(np.float64),uv.astype(np.float64),K.copy(),np.zeros(5),params=pr)
    except cv2.error: return None
    if not ok or inl is None or len(inl)<6: return None
    w=np.eye(4); w[:3,:3]=cv2.Rodrigues(rv)[0]; w[:3,3]=t.ravel(); return np.linalg.inv(w),inl.ravel()
def zat(depth,uv,scale):
    if depth is None: return None
    h,w=depth.shape; u=np.clip((uv[:,0]*scale).astype(int),1,w-2); v=np.clip((uv[:,1]*scale).astype(int),1,h-2); N=np.stack([depth[v+a,u+b] for a in(-1,0,1) for b in(-1,0,1)]); z=N[4].copy(); z[(N.min(0)<=.15)|(np.ptp(N,axis=0)>.06*np.maximum(z,1))|(z>4.5)]=np.nan; return z
class Localizer:
    def __init__(s,map,nkp=2048): s.m=map; s.net=Net(nkp)
    def __call__(s,rgb,K,depth=None,rot=0,prior=None,topk=6,render_iters=1,rw=640):
        """rgb HxWx3 uint8 (undistorted), depth in metres aligned to rgb (any scale; 0=invalid), prior=c2w for tracking."""
        t0=time.time(); H,W=rgb.shape[:2]; q=s.net.extract(rgb,rot); sync(); t1=time.time(); ds=depth.shape[1]/W if depth is not None else 1
        uv,X=[],[]
        for j in s.m.retrieve(q,topk,prior):
            k=s.m.kf[j]; a,b=s.net.match(q,k); g=np.isfinite(k['X'][b,0])&(s.m.persistence(j)[b]>.25); uv.append(q['kp'][a[g]]); X.append(k['X'][b[g]])
        uv,X=np.concatenate(uv),np.concatenate(X); t2=time.time(); out=dict(ok=False,n=0,q=q,t_feat=t1-t0,t_match=t2-t1,nmatch=len(X)); th=4*W/1280; p=pnp(K,uv,X,th)
        if p is None: return out
        T,inl=p; T,cov=refine(T,K,uv[inl],X[inl],zat(depth,uv[inl],ds)); out.update(ok=True,T=T,T1=T,cov=cov,n=len(inl),ratio=len(inl)/len(X)); U0,X0=uv[inl],X[inl]; t3=time.time()
        if s.m.G is not None:
            from render import render
            sc=rw/W; Kr=K*sc; Hr=round(H*sc)
            for _ in range(render_iters):
                im,A,D=render(s.m.G,T,Kr[0,0],Kr[1,1],Kr[0,2],Kr[1,2],rw,Hr); r=s.net.extract((im*255).astype(np.uint8),rot); a,b=s.net.match(q,r); u,v=r['kp'][b].T
                z=zat(np.where(A>.9,D,0),r['kp'][b],1); g=np.isfinite(z); Y=np.stack([(u-Kr[0,2])/Kr[0,0]*z,(v-Kr[1,2])/Kr[1,1]*z,z],1)[g]@T[:3,:3].T+T[:3,3]; U=q['kp'][a][g]; out['nrender']=int(g.sum())
                if g.sum()<15: break
                Ua,Xa=np.r_[U0,U],np.r_[X0,Y]; c=(Xa-T[:3,3])@T[:3,:3]; e=np.linalg.norm(c[:,:2]/np.maximum(c[:,2:],.05)*K[0,0]+[K[0,2],K[1,2]]-Ua,axis=1); k=e<3*th
                T,cov=refine(T,K,Ua[k],Xa[k],zat(depth,Ua[k],ds)); out.update(T=T,cov=cov,nfinal=int(k.sum()))
        out.update(t_render=time.time()-t3,t=time.time()-t0); return out

class Atlas:
    """Several places, one map each. Scene is chosen by retrieval votes, then confirmed geometrically; sticky once locked."""
    def __init__(s,maps,nkp=2048): s.maps=maps; s.loc=Localizer(next(iter(maps.values())),nkp); s.cur=None
    def __call__(s,rgb,K,depth=None,rot=0,prior=None,**kw):
        if s.cur and prior is not None: s.loc.m=s.maps[s.cur]; r=s.loc(rgb,K,depth,rot,prior,**kw); r['scene']=s.cur; return r
        best=None
        for n,m in s.maps.items():
            s.loc.m=m; r=s.loc(rgb,K,depth,rot,**kw); r['scene']=n
            if best is None or r['n']>best['n']: best,sec=r,(best['n'] if best else 0)
            else: sec=max(sec,r['n'])
        best['margin']=best['n']/max(sec,1); return best
